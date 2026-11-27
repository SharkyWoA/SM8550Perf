/*
 * WinSM8550Perf.c - Qualcomm SM8550 (Kailua) EPSS CPU DVFS & Interrupt-Driven
 * TSENS Thermal Governor for Xiaomi Pad 6S Pro (sheng, Windows 11 ARM64).
 *
 * Verified against decompiled sheng.dtb & UniXNU-sheng CpuFreqProbe.cpp:
 *   - EPSS L3:    0x17D90000 (enable=0x00, LUT=0x100, vote=0x90)
 *   - EPSS D0..2: 0x17D91000 (Silver A510), 0x17D92000 (Gold A715/A710), 0x17D93000 (Prime X3)
 *   - TSENS0..2:  0x0C271000, 0x0C272000, 0x0C273000 (TM v2.4, status at +0xA0)
 *   - PnP StartDevice only (StartType=3): zero MMIO in DriverEntry, checks EPSS_REG_ENABLE
 *     before reading any cluster domain to prevent SError / WHEA 0x124.
 *   - ZERO POLLING: TSENS hardware threshold interrupts -> ISR -> DPC -> WorkItem.
 */
#include "win_hid_irq.h"
#include "sm8550_mmio.h"

#define EPSS_REG_ENABLE             0x0000U
#define EPSS_REG_DOMAIN_STATE       0x0020U
#define EPSS_REG_L3_VOTE            0x0090U
#define EPSS_REG_LUT_BASE           0x0100U
#define EPSS_REG_LUT_ROW_SIZE       4U
#define EPSS_REG_PERF_STATE         0x0320U
#define EPSS_MAX_LUT_ENTRIES        40U
#define EPSS_LUT_LFREQ_MASK         0x000000FFU /* mult of 19.2 MHz */

/* TSENS v2.4 TM register offsets */
#define TSENS_TM_INT_EN             0x0004U
#define TSENS_TM_UPPER_LOWER_STATUS 0x0008U
#define TSENS_TM_UPPER_LOWER_CLEAR  0x000CU
#define TSENS_TM_UPPER_LOWER_MASK   0x0010U
#define TSENS_TM_SN_UPPER_LOWER(n)  (0x0020U + (n) * 4U)
#define TSENS_TM_SN_STATUS(n)       (0x00A0U + (n) * 4U)
#define TSENS_SENSOR_VALID_BIT      (1U << 21)
#define TSENS_TEMP_MASK             0x00000FFFU
#define TSENS_INT_EN_UPPER_LOWER    (1U << 0)

#define THERMAL_NOMINAL_EXIT_MC     76000
#define THERMAL_THROTTLE_MC         82000
#define THERMAL_CRITICAL_MC         92000

#define IOCTL_PERF_GET_STATUS       0x80002000U
#define IOCTL_PERF_SET_CEILING      0x80002004U

typedef struct _PERF_STATUS_OUT {
    LONG  max_temp_mc;
    ULONG thermal_zone;
    ULONG lut_count[4];
    ULONG current_level[4];
    ULONG current_freq_khz[4];
} PERF_STATUS_OUT;

typedef struct _PERF_EXT {
    PDEVICE_OBJECT lower_dev;
    PDEVICE_OBJECT pdo;
    volatile void *epss_va[4];   /* L3, Silver, Gold, Gold+ */
    volatile void *tsens_va[3];  /* TSENS0, TSENS1, TSENS2 */
    PKINTERRUPT    tsens_irq;
    KDPC           irq_dpc;
    PIO_WORKITEM   work_item;
    volatile LONG  work_queued;
    volatile LONG  max_temp_mc;
    volatile ULONG thermal_zone;
    ULONG          lut_count[4];
    ULONG          lut_khz[4][EPSS_MAX_LUT_ENTRIES];
    volatile ULONG current_level[4];
    BOOLEAN        started;
} PERF_EXT;

static UNICODE_STRING g_DevName;
static UNICODE_STRING g_SymLink;

static void discover_epss_luts(PERF_EXT *ext) {
    for (uint32_t d = 0; d < 4; d++) {
        volatile void *base = ext->epss_va[d];
        ext->lut_count[d] = 0;
        if (!base) continue;
        if ((mmio_read32(base, EPSS_REG_ENABLE) & 1U) == 0U) continue;
        ULONG prev_khz = 0;
        for (uint32_t i = 0; i < EPSS_MAX_LUT_ENTRIES; i++) {
            uint32_t row = mmio_read32(base, EPSS_REG_LUT_BASE + i * EPSS_REG_LUT_ROW_SIZE);
            ULONG lval = row & EPSS_LUT_LFREQ_MASK;
            ULONG khz = lval * 19200U;
            if (khz == 0 || (i > 0 && khz == prev_khz)) break;
            ext->lut_khz[d][i] = khz;
            ext->lut_count[d] = i + 1U;
            prev_khz = khz;
        }
    }
}

static LONG read_tsens_max_mc(volatile void *base, uint32_t count) {
    LONG peak = 25000;
    if (!base) return peak;
    for (uint32_t i = 0; i < count; i++) {
        uint32_t v = mmio_read32(base, TSENS_TM_SN_STATUS(i));
        if (!(v & TSENS_SENSOR_VALID_BIT)) continue;
        int32_t raw = (int32_t)(v & TSENS_TEMP_MASK);
        if (raw & 0x800) raw |= ~0xFFF;
        LONG mc = (LONG)raw * 100;
        if (mc > peak && mc < 130000) peak = mc;
    }
    return peak;
}

static void program_tsens_thresholds(volatile void *base, uint32_t count, LONG low_mc, LONG high_mc) {
    if (!base) return;
    uint32_t low_dec  = (uint32_t)((low_mc / 100) & 0xFFF);
    uint32_t high_dec = (uint32_t)((high_mc / 100) & 0xFFF);
    uint32_t val = (high_dec << 12) | low_dec;
    for (uint32_t i = 0; i < count; i++) {
        mmio_write32(base, TSENS_TM_SN_UPPER_LOWER(i), val);
    }
    mmio_write32(base, TSENS_TM_UPPER_LOWER_CLEAR, 0xFFFFFFFFU);
    mmio_write32(base, TSENS_TM_UPPER_LOWER_MASK, 0U);
    mmio_write32(base, TSENS_TM_INT_EN, TSENS_INT_EN_UPPER_LOWER);
}

static void set_epss_ratio(PERF_EXT *ext, uint32_t domain, ULONG pct) {
    volatile void *base = ext->epss_va[domain];
    ULONG count = ext->lut_count[domain];
    if (!base || count == 0) return;
    if ((mmio_read32(base, EPSS_REG_ENABLE) & 1U) == 0U) return;
    ULONG idx = ((count - 1U) * pct) / 100U;
    if (idx >= count) idx = count - 1U;
    if (domain == 0) {
        mmio_write32(base, EPSS_REG_L3_VOTE, idx);
    } else {
        mmio_write32(base, EPSS_REG_PERF_STATE, idx);
    }
    ext->current_level[domain] = idx;
}

static void evaluate_thermal_policy(PERF_EXT *ext) {
    LONG peak = 25000;
    for (uint32_t t = 0; t < 3; t++) {
        LONG m = read_tsens_max_mc(ext->tsens_va[t], 16);
        if (m > peak) peak = m;
    }
    ext->max_temp_mc = peak;

    ULONG zone = ext->thermal_zone;
    if (peak >= THERMAL_CRITICAL_MC) zone = 2;
    else if (peak >= THERMAL_THROTTLE_MC) zone = 1;
    else if (peak <= THERMAL_NOMINAL_EXIT_MC) zone = 0;
    ext->thermal_zone = zone;

    ULONG ratio = (zone == 0) ? 100U : (zone == 1 ? 75U : 50U);
    for (uint32_t d = 0; d < 4; d++) set_epss_ratio(ext, d, ratio);

    LONG lo = (zone == 0) ? 0 : (zone == 1 ? THERMAL_NOMINAL_EXIT_MC : THERMAL_THROTTLE_MC);
    LONG hi = (zone == 0) ? THERMAL_THROTTLE_MC : (zone == 1 ? THERMAL_CRITICAL_MC : 105000);
    for (uint32_t t = 0; t < 3; t++) program_tsens_thresholds(ext->tsens_va[t], 16, lo, hi);
}

static VOID TsensWorkItem(PDEVICE_OBJECT Dev, PVOID Context) {
    (void)Context;
    PERF_EXT *ext = (PERF_EXT *)Dev->DeviceExtension;
    __atomic_store_n(&ext->work_queued, 0, __ATOMIC_RELEASE);
    if (ext->started) evaluate_thermal_policy(ext);
}

static VOID TsensIrqDpc(PKDPC Dpc, PVOID DeferredContext, PVOID Arg1, PVOID Arg2) {
    (void)Dpc; (void)Arg1; (void)Arg2;
    PDEVICE_OBJECT dev = (PDEVICE_OBJECT)DeferredContext;
    PERF_EXT *ext = (PERF_EXT *)dev->DeviceExtension;
    if (ext->work_item && __atomic_exchange_n(&ext->work_queued, 1, __ATOMIC_ACQ_REL) == 0) {
        IoQueueWorkItem(ext->work_item, TsensWorkItem, DelayedWorkQueue, NULL);
    }
}

static BOOLEAN TsensIsr(PKINTERRUPT Interrupt, PVOID ServiceContext) {
    (void)Interrupt;
    PDEVICE_OBJECT dev = (PDEVICE_OBJECT)ServiceContext;
    PERF_EXT *ext = (PERF_EXT *)dev->DeviceExtension;
    BOOLEAN handled = FALSE;
    for (uint32_t t = 0; t < 3; t++) {
        if (ext->tsens_va[t]) {
            uint32_t st = mmio_read32(ext->tsens_va[t], TSENS_TM_UPPER_LOWER_STATUS);
            if (st) { mmio_write32(ext->tsens_va[t], TSENS_TM_UPPER_LOWER_CLEAR, st); handled = TRUE; }
        }
    }
    if (handled) KeInsertQueueDpc(&ext->irq_dpc, NULL, NULL);
    return handled;
}

static void perf_cleanup_hw(PERF_EXT *ext) {
    ext->started = FALSE;
    if (ext->tsens_irq) {
        IO_DISCONNECT_INTERRUPT_PARAMETERS d = { CONNECT_LINE_BASED, { ext->tsens_irq } };
        IoDisconnectInterruptEx(&d);
        ext->tsens_irq = NULL;
    }
    if (ext->work_item) { IoFreeWorkItem(ext->work_item); ext->work_item = NULL; }
    for (uint32_t i = 0; i < 4; i++) {
        if (ext->epss_va[i]) { MmUnmapIoSpace((PVOID)ext->epss_va[i], SM8550_SZ_EPSS_DOMAIN); ext->epss_va[i] = NULL; }
    }
    for (uint32_t i = 0; i < 3; i++) {
        if (ext->tsens_va[i]) { MmUnmapIoSpace((PVOID)ext->tsens_va[i], SM8550_SZ_TSENS_TM); ext->tsens_va[i] = NULL; }
    }
}

static NTSTATUS PerfPnp(PDEVICE_OBJECT Dev, PIRP Irp) {
    PERF_EXT *ext = (PERF_EXT *)Dev->DeviceExtension;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    UCHAR minor = sl->MinorFunction;

    if (minor == IRP_MN_START_DEVICE && !ext->started) {
        static const uint64_t epss_pa[4] = {
            SM8550_PA_EPSS_L3, SM8550_PA_EPSS_SILVER, SM8550_PA_EPSS_GOLD, SM8550_PA_EPSS_GOLD_PLUS
        };
        static const uint64_t tsens_pa[3] = {
            SM8550_PA_TSENS0_TM, SM8550_PA_TSENS1_TM, SM8550_PA_TSENS2_TM
        };
        for (uint32_t i = 0; i < 4; i++) {
            PHYSICAL_ADDRESS pa; pa.QuadPart = (LONGLONG)epss_pa[i];
            ext->epss_va[i] = MmMapIoSpace(pa, SM8550_SZ_EPSS_DOMAIN, MmNonCached);
        }
        for (uint32_t i = 0; i < 3; i++) {
            PHYSICAL_ADDRESS pa; pa.QuadPart = (LONGLONG)tsens_pa[i];
            ext->tsens_va[i] = MmMapIoSpace(pa, SM8550_SZ_TSENS_TM, MmNonCached);
        }
        discover_epss_luts(ext);
        KeInitializeDpc(&ext->irq_dpc, TsensIrqDpc, Dev);
        ext->work_item = IoAllocateWorkItem(Dev);
        ext->started = TRUE;
        evaluate_thermal_policy(ext);

        IO_CONNECT_INTERRUPT_PARAMETERS p;
        for (size_t i = 0; i < sizeof(p); i++) ((uint8_t *)&p)[i] = 0;
        p.Version = CONNECT_LINE_BASED;
        p.LineBased.PhysicalDeviceObject = ext->pdo;
        p.LineBased.InterruptObject = &ext->tsens_irq;
        p.LineBased.ServiceRoutine = TsensIsr;
        p.LineBased.ServiceContext = Dev;
        IoConnectInterruptEx(&p);
    } else if (minor == IRP_MN_REMOVE_DEVICE) {
        perf_cleanup_hw(ext);
        IoDeleteSymbolicLink(&g_SymLink);
        PDEVICE_OBJECT lower = ext->lower_dev;
        IoSkipCurrentIrpStackLocation(Irp);
        NTSTATUS st = IoCallDriver(lower, Irp);
        IoDetachDevice(lower);
        IoDeleteDevice(Dev);
        return st;
    }

    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(ext->lower_dev, Irp);
}

static NTSTATUS PerfDispatch(PDEVICE_OBJECT Dev, PIRP Irp) {
    PERF_EXT *ext = (PERF_EXT *)Dev->DeviceExtension;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    NTSTATUS st = STATUS_SUCCESS;
    ULONG_PTR info = 0;

    if (sl->MajorFunction == IRP_MJ_DEVICE_CONTROL && ext->started) {
        ULONG code = sl->Parameters.DeviceIoControl.IoControlCode;
        ULONG out_len = sl->Parameters.DeviceIoControl.OutputBufferLength;
        ULONG in_len  = sl->Parameters.DeviceIoControl.InputBufferLength;
        if (code == IOCTL_PERF_GET_STATUS && out_len >= sizeof(PERF_STATUS_OUT) && Irp->AssociatedIrp.SystemBuffer) {
            evaluate_thermal_policy(ext);
            PERF_STATUS_OUT *o = (PERF_STATUS_OUT *)Irp->AssociatedIrp.SystemBuffer;
            o->max_temp_mc = ext->max_temp_mc;
            o->thermal_zone = ext->thermal_zone;
            for (uint32_t d = 0; d < 4; d++) {
                o->lut_count[d] = ext->lut_count[d];
                o->current_level[d] = ext->current_level[d];
                o->current_freq_khz[d] = ext->lut_khz[d][ext->current_level[d]];
            }
            info = sizeof(PERF_STATUS_OUT);
        } else if (code == IOCTL_PERF_SET_CEILING && in_len >= sizeof(ULONG) && Irp->AssociatedIrp.SystemBuffer) {
            ULONG pct = *(ULONG *)Irp->AssociatedIrp.SystemBuffer;
            if (pct > 100) pct = 100;
            for (uint32_t d = 0; d < 4; d++) set_epss_ratio(ext, d, pct);
        } else if (out_len >= sizeof(LONG) && Irp->AssociatedIrp.SystemBuffer) {
            *(LONG *)Irp->AssociatedIrp.SystemBuffer = ext->max_temp_mc;
            info = sizeof(LONG);
        } else {
            st = STATUS_BUFFER_TOO_SMALL;
        }
    }
    Irp->IoStatus.Status = st;
    Irp->IoStatus.Information = info;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return st;
}

static NTSTATUS PerfAddDevice(PDRIVER_OBJECT DriverObject, PDEVICE_OBJECT PhysicalDeviceObject) {
    PDEVICE_OBJECT fdo = NULL;
    RtlInitUnicodeString(&g_DevName, L"\\Device\\WinSM8550Perf");
    RtlInitUnicodeString(&g_SymLink, L"\\DosDevices\\WinSM8550Perf");
    NTSTATUS st = IoCreateDevice(DriverObject, sizeof(PERF_EXT), &g_DevName, FILE_DEVICE_UNKNOWN, FILE_DEVICE_SECURE_OPEN, FALSE, &fdo);
    if (!NT_SUCCESS(st)) return st;
    PERF_EXT *ext = (PERF_EXT *)fdo->DeviceExtension;
    for (size_t i = 0; i < sizeof(*ext); i++) ((uint8_t *)ext)[i] = 0;
    ext->pdo = PhysicalDeviceObject;
    ext->lower_dev = IoAttachDeviceToDeviceStack(fdo, PhysicalDeviceObject);
    if (!ext->lower_dev) { IoDeleteDevice(fdo); return STATUS_UNSUCCESSFUL; }
    IoCreateSymbolicLink(&g_SymLink, &g_DevName);
    fdo->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
}

static VOID PerfUnload(PDRIVER_OBJECT DriverObject) { (void)DriverObject; }

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    (void)RegistryPath;
    DriverObject->DriverUnload = PerfUnload;
    DriverObject->DriverExtension->AddDevice = PerfAddDevice;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) DriverObject->MajorFunction[i] = PerfDispatch;
    DriverObject->MajorFunction[IRP_MJ_PNP] = PerfPnp;
    return STATUS_SUCCESS;
}
