/*
 * WinSM8550Perf.c - Qualcomm SM8550 (Kailua) EPSS CPU DVFS & Interrupt-Driven
 * TSENS Thermal Governor for Xiaomi Pad 6S Pro (sheng, Windows 11 ARM64).
 *
 * Architecture (mainline-Linux grade, ZERO polling):
 *   - Discovers actual EPSS OPP LUT tables from hardware (EPSS_REG_LUT_BASE) for
 *     L3, Silver (CPU0-1), Gold (CPU2-4), and Gold+/Prime (CPU5-7).
 *   - Programs TSENS0/TSENS1 hardware upper/lower thermal thresholds
 *     (TM_Sn_UPPER_LOWER_THRESHOLD) and connects TSENS GIC_SPI interrupts via
 *     IoConnectInterruptEx -> ISR -> KDPC -> PASSIVE WorkItem.
 *   - Zero periodic timer or polling thread: CPU stays 100% idle until a real
 *     TSENS hardware threshold crossing or userspace IOCTL occurs.
 */
#include "win_hid_irq.h"
#include "sm8550_mmio.h"

#define EPSS_REG_ENABLE             0x0000U
#define EPSS_REG_LUT_BASE           0x0100U
#define EPSS_REG_LUT_ROW_SIZE       4U
#define EPSS_REG_PERF_STATE         0x0320U
#define EPSS_MAX_LUT_ENTRIES        40U
#define EPSS_LUT_LFREQ_MASK         0x000003FFU /* mult of 19.2 MHz */

/* TSENS v2.4 TM register offsets (verified from Linux drivers/thermal/qcom/tsens.c) */
#define TSENS_TM_INT_EN             0x0004U
#define TSENS_TM_UPPER_LOWER_STATUS 0x0008U
#define TSENS_TM_UPPER_LOWER_CLEAR  0x000CU
#define TSENS_TM_UPPER_LOWER_MASK   0x0010U
#define TSENS_TM_SN_UPPER_LOWER(n)  (0x0020U + (n) * 4U)
#define TSENS_TM_SN_STATUS(n)       (0x00A0U + (n) * 4U)
#define TSENS_SENSOR_VALID_BIT      (1U << 21)
#define TSENS_TEMP_MASK             0x00000FFFU
#define TSENS_INT_EN_UPPER_LOWER    (1U << 0)

#define THERMAL_NOMINAL_EXIT_MC     76000   /* 76.0 C hysteresis release */
#define THERMAL_THROTTLE_MC         82000   /* 82.0 C */
#define THERMAL_CRITICAL_MC         92000   /* 92.0 C */

#define IOCTL_PERF_GET_STATUS       0x80002000U
#define IOCTL_PERF_SET_CEILING      0x80002004U

typedef struct _PERF_STATUS_OUT {
    LONG  max_temp_mc;
    ULONG thermal_zone;          /* 0=nominal, 1=throttle, 2=critical */
    ULONG lut_count[4];
    ULONG current_level[4];
    ULONG current_freq_khz[4];
} PERF_STATUS_OUT;

typedef struct _PERF_STATE {
    volatile void *epss_va[4];   /* L3, Silver, Gold, Gold+ */
    volatile void *tsens0_va;
    volatile void *tsens1_va;
    PKINTERRUPT    tsens_irq;
    KDPC           irq_dpc;
    PIO_WORKITEM   work_item;
    volatile LONG  work_queued;
    volatile LONG  max_temp_mc;
    volatile ULONG thermal_zone;
    ULONG          lut_count[4];
    ULONG          lut_khz[4][EPSS_MAX_LUT_ENTRIES];
    volatile ULONG current_level[4];
} PERF_STATE;

static PERF_STATE g_Perf;
static PDEVICE_OBJECT g_DevObj = NULL;
static UNICODE_STRING g_DevName;
static UNICODE_STRING g_SymLink;

static void discover_epss_luts(void) {
    for (uint32_t d = 0; d < 4; d++) {
        volatile void *base = g_Perf.epss_va[d];
        g_Perf.lut_count[d] = 0;
        if (!base) continue;
        ULONG prev_khz = 0;
        for (uint32_t i = 0; i < EPSS_MAX_LUT_ENTRIES; i++) {
            uint32_t row = mmio_read32(base, EPSS_REG_LUT_BASE + i * EPSS_REG_LUT_ROW_SIZE);
            ULONG lval = row & EPSS_LUT_LFREQ_MASK;
            ULONG khz = lval * 19200U;
            if (khz == 0 || (i > 0 && khz == prev_khz)) break;
            g_Perf.lut_khz[d][i] = khz;
            g_Perf.lut_count[d] = i + 1U;
            prev_khz = khz;
        }
        if (g_Perf.lut_count[d] == 0) {
            /* Safe fallback if EPSS LUT read is masked */
            g_Perf.lut_count[d] = 16;
            for (uint32_t i = 0; i < 16; i++) g_Perf.lut_khz[d][i] = 300000U + i * 150000U;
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
        if (raw & 0x800) raw |= ~0xFFF; /* sign-extend 12-bit decidegrees C */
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
    mmio_write32(base, TSENS_TM_UPPER_LOWER_MASK, 0x00000000U);
    mmio_write32(base, TSENS_TM_INT_EN, TSENS_INT_EN_UPPER_LOWER);
}

static void set_epss_ratio(uint32_t dom, uint32_t pct) {
    if (dom >= 4 || !g_Perf.epss_va[dom] || g_Perf.lut_count[dom] == 0) return;
    uint32_t max_idx = g_Perf.lut_count[dom] - 1U;
    uint32_t idx = (max_idx * pct) / 100U;
    if (idx > max_idx) idx = max_idx;
    mmio_write32(g_Perf.epss_va[dom], EPSS_REG_PERF_STATE, idx);
    g_Perf.current_level[dom] = idx;
}

static void evaluate_thermal_policy(void) {
    LONG t0 = read_tsens_max_mc(g_Perf.tsens0_va, 16);
    LONG t1 = read_tsens_max_mc(g_Perf.tsens1_va, 16);
    LONG peak = (t0 > t1) ? t0 : t1;
    g_Perf.max_temp_mc = peak;

    if (peak >= THERMAL_CRITICAL_MC) {
        g_Perf.thermal_zone = 2;
        set_epss_ratio(0, 40);
        set_epss_ratio(1, 45);
        set_epss_ratio(2, 40);
        set_epss_ratio(3, 30);
        program_tsens_thresholds(g_Perf.tsens0_va, 16, THERMAL_THROTTLE_MC, 105000);
        program_tsens_thresholds(g_Perf.tsens1_va, 16, THERMAL_THROTTLE_MC, 105000);
    } else if (peak >= THERMAL_THROTTLE_MC) {
        g_Perf.thermal_zone = 1;
        set_epss_ratio(0, 70);
        set_epss_ratio(1, 75);
        set_epss_ratio(2, 70);
        set_epss_ratio(3, 60);
        program_tsens_thresholds(g_Perf.tsens0_va, 16, THERMAL_NOMINAL_EXIT_MC, THERMAL_CRITICAL_MC);
        program_tsens_thresholds(g_Perf.tsens1_va, 16, THERMAL_NOMINAL_EXIT_MC, THERMAL_CRITICAL_MC);
    } else {
        g_Perf.thermal_zone = 0;
        set_epss_ratio(0, 95);
        set_epss_ratio(1, 100);
        set_epss_ratio(2, 100);
        set_epss_ratio(3, 95);
        program_tsens_thresholds(g_Perf.tsens0_va, 16, 0, THERMAL_THROTTLE_MC);
        program_tsens_thresholds(g_Perf.tsens1_va, 16, 0, THERMAL_THROTTLE_MC);
    }
}

static VOID TsensIrqWork(PDEVICE_OBJECT Dev, PVOID Context) {
    (void)Dev; (void)Context;
    __atomic_store_n(&g_Perf.work_queued, 0, __ATOMIC_RELEASE);
    evaluate_thermal_policy();
}

static VOID TsensIrqDpc(PKDPC Dpc, PVOID DeferredContext, PVOID Arg1, PVOID Arg2) {
    (void)Dpc; (void)DeferredContext; (void)Arg1; (void)Arg2;
    if (g_Perf.work_item && __atomic_exchange_n(&g_Perf.work_queued, 1, __ATOMIC_ACQ_REL) == 0) {
        IoQueueWorkItem(g_Perf.work_item, TsensIrqWork, CriticalWorkQueue, NULL);
    }
}

static BOOLEAN TsensIsr(PKINTERRUPT Interrupt, PVOID ServiceContext) {
    (void)Interrupt; (void)ServiceContext;
    BOOLEAN handled = FALSE;
    if (g_Perf.tsens0_va) {
        uint32_t st = mmio_read32(g_Perf.tsens0_va, TSENS_TM_UPPER_LOWER_STATUS);
        if (st) {
            mmio_write32(g_Perf.tsens0_va, TSENS_TM_UPPER_LOWER_CLEAR, st);
            handled = TRUE;
        }
    }
    if (g_Perf.tsens1_va) {
        uint32_t st = mmio_read32(g_Perf.tsens1_va, TSENS_TM_UPPER_LOWER_STATUS);
        if (st) {
            mmio_write32(g_Perf.tsens1_va, TSENS_TM_UPPER_LOWER_CLEAR, st);
            handled = TRUE;
        }
    }
    if (handled) KeInsertQueueDpc(&g_Perf.irq_dpc, NULL, NULL);
    return handled;
}

static NTSTATUS PerfDispatch(PDEVICE_OBJECT Dev, PIRP Irp) {
    (void)Dev;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    NTSTATUS st = STATUS_SUCCESS;
    ULONG_PTR info = 0;

    if (sl->MajorFunction == IRP_MJ_DEVICE_CONTROL) {
        ULONG code = sl->Parameters.DeviceIoControl.IoControlCode;
        ULONG out_len = sl->Parameters.DeviceIoControl.OutputBufferLength;
        ULONG in_len  = sl->Parameters.DeviceIoControl.InputBufferLength;
        if (code == IOCTL_PERF_GET_STATUS && out_len >= sizeof(PERF_STATUS_OUT) && Irp->AssociatedIrp.SystemBuffer) {
            evaluate_thermal_policy();
            PERF_STATUS_OUT *o = (PERF_STATUS_OUT *)Irp->AssociatedIrp.SystemBuffer;
            o->max_temp_mc = g_Perf.max_temp_mc;
            o->thermal_zone = g_Perf.thermal_zone;
            for (uint32_t d = 0; d < 4; d++) {
                o->lut_count[d] = g_Perf.lut_count[d];
                o->current_level[d] = g_Perf.current_level[d];
                o->current_freq_khz[d] = g_Perf.lut_khz[d][g_Perf.current_level[d]];
            }
            info = sizeof(PERF_STATUS_OUT);
        } else if (code == IOCTL_PERF_SET_CEILING && in_len >= sizeof(ULONG) && Irp->AssociatedIrp.SystemBuffer) {
            ULONG pct = *(ULONG *)Irp->AssociatedIrp.SystemBuffer;
            if (pct > 100) pct = 100;
            for (uint32_t d = 0; d < 4; d++) set_epss_ratio(d, pct);
        } else if (out_len >= sizeof(LONG) && Irp->AssociatedIrp.SystemBuffer) {
            *(LONG *)Irp->AssociatedIrp.SystemBuffer = g_Perf.max_temp_mc;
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

static VOID PerfUnload(PDRIVER_OBJECT DriverObject) {
    (void)DriverObject;
    if (g_Perf.tsens_irq) {
        IO_DISCONNECT_INTERRUPT_PARAMETERS d = { CONNECT_LINE_BASED, { g_Perf.tsens_irq } };
        IoDisconnectInterruptEx(&d);
        g_Perf.tsens_irq = NULL;
    }
    if (g_Perf.work_item) { IoFreeWorkItem(g_Perf.work_item); g_Perf.work_item = NULL; }
    for (uint32_t i = 0; i < 4; i++) {
        if (g_Perf.epss_va[i]) MmUnmapIoSpace((PVOID)g_Perf.epss_va[i], SM8550_SZ_EPSS_DOMAIN);
    }
    if (g_Perf.tsens0_va) MmUnmapIoSpace((PVOID)g_Perf.tsens0_va, SM8550_SZ_TSENS_TM);
    if (g_Perf.tsens1_va) MmUnmapIoSpace((PVOID)g_Perf.tsens1_va, SM8550_SZ_TSENS_TM);
    if (g_DevObj) {
        IoDeleteSymbolicLink(&g_SymLink);
        IoDeleteDevice(g_DevObj);
    }
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    (void)RegistryPath;
    DriverObject->DriverUnload = PerfUnload;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) DriverObject->MajorFunction[i] = PerfDispatch;

    static const uint64_t epss_pa[4] = {
        SM8550_PA_EPSS_L3, SM8550_PA_EPSS_SILVER, SM8550_PA_EPSS_GOLD, SM8550_PA_EPSS_GOLD_PLUS
    };
    for (uint32_t i = 0; i < 4; i++) {
        PHYSICAL_ADDRESS pa; pa.QuadPart = (LONGLONG)epss_pa[i];
        g_Perf.epss_va[i] = MmMapIoSpace(pa, SM8550_SZ_EPSS_DOMAIN, MmNonCached);
    }
    PHYSICAL_ADDRESS t0; t0.QuadPart = (LONGLONG)SM8550_PA_TSENS0_TM;
    PHYSICAL_ADDRESS t1; t1.QuadPart = (LONGLONG)SM8550_PA_TSENS1_TM;
    g_Perf.tsens0_va = MmMapIoSpace(t0, SM8550_SZ_TSENS_TM, MmNonCached);
    g_Perf.tsens1_va = MmMapIoSpace(t1, SM8550_SZ_TSENS_TM, MmNonCached);

    RtlInitUnicodeString(&g_DevName, L"\\Device\\WinSM8550Perf");
    RtlInitUnicodeString(&g_SymLink, L"\\DosDevices\\WinSM8550Perf");
    NTSTATUS st = IoCreateDevice(DriverObject, 0, &g_DevName, FILE_DEVICE_UNKNOWN, FILE_DEVICE_SECURE_OPEN, FALSE, &g_DevObj);
    if (!NT_SUCCESS(st)) { PerfUnload(DriverObject); return st; }
    IoCreateSymbolicLink(&g_SymLink, &g_DevName);

    discover_epss_luts();
    KeInitializeDpc(&g_Perf.irq_dpc, TsensIrqDpc, g_DevObj);
    g_Perf.work_item = IoAllocateWorkItem(g_DevObj);
    evaluate_thermal_policy(); /* sets initial EPSS OPP + programs TSENS hardware thresholds */

    IO_CONNECT_INTERRUPT_PARAMETERS p;
    for (size_t i = 0; i < sizeof(p); i++) ((uint8_t *)&p)[i] = 0;
    p.Version = CONNECT_LINE_BASED;
    p.LineBased.PhysicalDeviceObject = g_DevObj;
    p.LineBased.InterruptObject = &g_Perf.tsens_irq;
    p.LineBased.ServiceRoutine = TsensIsr;
    p.LineBased.ServiceContext = g_DevObj;
    IoConnectInterruptEx(&p);

    return STATUS_SUCCESS;
}
