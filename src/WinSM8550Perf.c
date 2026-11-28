/*
 * WinSM8550Perf.c - Qualcomm SM8550 (Kailua) EPSS CPU DVFS & Read-Only TSENS v2
 * Thermal Monitor for Xiaomi Pad 6S Pro (sheng, Windows 11 ARM64).
 *
 * Strictly matches verified mainline Linux (qcom-cpufreq-hw.c, osm-l3.c, tsens-v2.c)
 * and UniXNU-sheng (CpuFreqProbe.cpp, ThermalProbe.h):
 *   - EPSS L3:    0x17D90000 (enable=0x00, LUT=0x100, vote=0x90)
 *   - EPSS D0..2: 0x17D91000 (3x A510), 0x17D92000 (4x A715/A710), 0x17D93000 (1x X3)
 *   - TSENS0..2:  0x0C271000, 0x0C272000, 0x0C273000 (read-only status @ 0xA0+4*n)
 *   - Proper WDM IRP_MJ_POWER (PoStartNextPowerIrp + PoCallDriver) for Modern Standby S0ix
 *   - Write-through diagnostics to C:\Users\Public\winsheng_perf.log
 */
#include "win_hid_irq.h"
#include "sm8550_mmio.h"
#include "winsheng_klog.h"

#define EPSS_REG_ENABLE             0x0000U
#define EPSS_REG_DOMAIN_STATE       0x0020U
#define EPSS_REG_L3_VOTE            0x0090U
#define EPSS_REG_DCVS_CTRL          0x00B0U
#define EPSS_REG_LUT_BASE           0x0100U
#define EPSS_REG_LUT_ROW_SIZE       4U
#define EPSS_REG_PERF_STATE         0x0320U
#define EPSS_MAX_LUT_ENTRIES        40U
#define EPSS_XO_KHZ                 19200U
#define EPSS_GPLL_HALF_KHZ          300000U

#define TSENS_TM_SN_STATUS(n)       (0x00A0U + (n) * 4U)
#define TSENS_SENSOR_VALID_BIT      (1U << 21)
#define TSENS_TEMP_MASK             0x00000FFFU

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
    volatile void *epss_va[4];   /* L3, Silver, Gold, Prime */
    volatile void *tsens_va[3];  /* TSENS0, TSENS1, TSENS2 */
    volatile LONG  max_temp_mc;
    volatile ULONG thermal_zone;
    ULONG          lut_count[4];
    ULONG          lut_khz[4][EPSS_MAX_LUT_ENTRIES];
    ULONG          best_non_turbo[4];
    volatile ULONG current_level[4];
    volatile LONG  stopping;
    volatile LONG  wdt_ping_rc;
    volatile LONG  wdt_dis_rc;
    volatile LONG  wdt_en_rc;
    volatile LONG  wdt_pet_rc;
    volatile ULONG wdt_ping_cnt;
    PVOID          wdt_thread_obj;
    BOOLEAN        started;
} PERF_EXT;

static void sample_and_log(PERF_EXT *ext);

static inline int64_t sm8550_wdt_smc(uint64_t fn, uint64_t a1, uint64_t a2) {
    register uint64_t x0 __asm__("x0") = fn;
    register uint64_t x1 __asm__("x1") = a1;
    register uint64_t x2 __asm__("x2") = a2;
    register uint64_t x3 __asm__("x3") = 0;
    __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
                     : : "memory", "x4", "x5", "x6", "x7", "x8", "x9", "x10",
                         "x11", "x12", "x13", "x14", "x15", "x16", "x17");
    return (int64_t)x0;
}

/* Reload the 60s TZ hardware WDT: DISABLE -> SET_TIME(60000,60000) -> ENABLE -> PING. */
static inline int64_t sm8550_wdt_reload_60s(PERF_EXT *ext) {
    int64_t r_dis = sm8550_wdt_smc(0x86000005ULL, 2ULL, 0ULL);               /* BR_WDT_DISABLE */
    int64_t r_set = sm8550_wdt_smc(0x86000008ULL, 60000ULL, 60000ULL);       /* BR_WDT_SET_TIME 60s */
    int64_t r_en  = sm8550_wdt_smc(0x86000005ULL, 3ULL, 0ULL);               /* BR_WDT_ENABLE */
    int64_t r_pet = sm8550_wdt_smc(0x86000007ULL, 0ULL, 0ULL);               /* BR_WDT_PING */
    ext->wdt_dis_rc = (LONG)r_dis;
    ext->wdt_ping_rc = (LONG)r_set;
    ext->wdt_en_rc = (LONG)r_en;
    ext->wdt_pet_rc = (LONG)r_pet;
    return r_set;
}

/* Bounded test-mode WDT extender: reloads the 60s WDT every 15s for up to 10
 * rounds (150s), giving a 210s max boot window while guaranteeing a hardware
 * reset to Fastboot if Windows hangs. Flushes log on EVERY tick for visibility. */
static VOID PerfWdtPingThread(PVOID Ctx) {
    PERF_EXT *ext = (PERF_EXT *)Ctx;
    for (uint32_t i = 0; i < 10U; i++) {
        LARGE_INTEGER iv;
        iv.QuadPart = -150000000LL; /* 15s */
        (void)KeDelayExecutionThread(KernelMode, FALSE, &iv);
        if (__atomic_load_n(&ext->stopping, __ATOMIC_ACQUIRE)) break;
        (void)sm8550_wdt_reload_60s(ext);
        ext->wdt_ping_cnt++;
        sample_and_log(ext);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static UNICODE_STRING g_DevName;
static UNICODE_STRING g_SymLink;
static WINSHENG_KLOG  g_PerfLog;
static const WCHAR    g_PerfLogPath[] = L"\\??\\C:\\Users\\Public\\winsheng_perf.log";

static const uint32_t g_DomainCpus[4] = { 1U, 3U, 4U, 1U };

static inline ULONG epss_lut_khz(uint32_t row) {
    return (row >> 30) ? (EPSS_XO_KHZ * (row & 0xFFU)) : EPSS_GPLL_HALF_KHZ;
}

static void discover_epss_luts(PERF_EXT *ext) {
    for (uint32_t d = 0; d < 4; d++) {
        volatile void *base = ext->epss_va[d];
        ext->lut_count[d] = 0;
        ext->best_non_turbo[d] = 0;
        if (!base) continue;
        if ((mmio_read32(base, EPSS_REG_ENABLE) & 1U) == 0U) continue;
        ULONG prev_khz = 0;
        ULONG best_idx = 0;
        ULONG best_khz = 0;
        for (uint32_t i = 0; i < EPSS_MAX_LUT_ENTRIES; i++) {
            uint32_t row = mmio_read32(base, EPSS_REG_LUT_BASE + i * EPSS_REG_LUT_ROW_SIZE);
            ULONG khz = epss_lut_khz(row);
            if (i > 0 && khz == prev_khz) break;
            ext->lut_khz[d][i] = khz;
            ext->lut_count[d] = i + 1U;
            prev_khz = khz;
            if (d > 0 && (((row >> 16) & 7U) == 1U)) continue; /* turbo row */
            if (khz >= best_khz) { best_khz = khz; best_idx = i; }
        }
        ext->best_non_turbo[d] = best_idx;
    }
}

static LONG read_tsens_max_mc(volatile void *base) {
    LONG peak = 20000;
    if (!base) return peak;
    for (uint32_t s = 0; s < 16U; s++) {
        uint32_t r[3];
        int32_t picked = 0;
        BOOLEAN ok = FALSE;
        for (uint32_t k = 0; k < 3U; k++) r[k] = mmio_read32(base, TSENS_TM_SN_STATUS(s));
        for (uint32_t k = 0; k < 3U; k++) {
            if (r[k] & TSENS_SENSOR_VALID_BIT) {
                uint32_t f = r[k] & TSENS_TEMP_MASK;
                picked = (f & 0x800U) ? ((int32_t)f - 0x1000) : (int32_t)f;
                ok = TRUE;
                break;
            }
        }
        if (!ok) {
            for (uint32_t k = 1U; k < 3U; k++) {
                if ((r[k] & TSENS_TEMP_MASK) == (r[k - 1U] & TSENS_TEMP_MASK)) {
                    uint32_t f = r[k] & TSENS_TEMP_MASK;
                    picked = (f & 0x800U) ? ((int32_t)f - 0x1000) : (int32_t)f;
                    ok = TRUE;
                    break;
                }
            }
        }
        if (!ok) continue;
        LONG mc = (LONG)picked * 100;
        if (mc > peak && mc < 130000) peak = mc;
    }
    return peak;
}

static void vote_epss_level(PERF_EXT *ext, uint32_t domain, ULONG idx) {
    volatile void *base = ext->epss_va[domain];
    ULONG count = ext->lut_count[domain];
    if (!base || count == 0U) return;
    if ((mmio_read32(base, EPSS_REG_ENABLE) & 1U) == 0U) return;
    if (idx >= count) idx = count - 1U;
    if (domain == 0U) {
        mmio_write32(base, EPSS_REG_L3_VOTE, idx);
    } else {
        mmio_write32(base, EPSS_REG_PERF_STATE, idx);
        if (mmio_read32(base, EPSS_REG_DCVS_CTRL) & 1U) {
            for (uint32_t c = 1U; c < g_DomainCpus[domain]; c++) {
                mmio_write32(base, EPSS_REG_PERF_STATE + c * 4U, idx);
            }
        }
    }
    ext->current_level[domain] = idx;
}

static void sample_and_log(PERF_EXT *ext) {
    LONG t0 = read_tsens_max_mc(ext->tsens_va[0]);
    LONG t1 = read_tsens_max_mc(ext->tsens_va[1]);
    LONG t2 = read_tsens_max_mc(ext->tsens_va[2]);
    LONG peak = t0;
    if (t1 > peak) peak = t1;
    if (t2 > peak) peak = t2;
    ext->max_temp_mc = peak;
    ext->thermal_zone = (peak >= 90000) ? 2U : ((peak >= 80000) ? 1U : 0U);

    klog_reset(&g_PerfLog);
    klog_str(&g_PerfLog, "=== WinSM8550Perf v1.0.11.0 (EPSS DVFS + TSENS v2 + 60s WDT Reload) ===\r\n");
    klog_str(&g_PerfLog, "WDT_PING: dis="); klog_i32(&g_PerfLog, ext->wdt_dis_rc);
    klog_str(&g_PerfLog, " set="); klog_i32(&g_PerfLog, ext->wdt_ping_rc);
    klog_str(&g_PerfLog, " en="); klog_i32(&g_PerfLog, ext->wdt_en_rc);
    klog_str(&g_PerfLog, " pet="); klog_i32(&g_PerfLog, ext->wdt_pet_rc);
    klog_str(&g_PerfLog, " cnt="); klog_u32(&g_PerfLog, ext->wdt_ping_cnt);
    klog_nl(&g_PerfLog);
    klog_str(&g_PerfLog, "TSENS_MAX_MC: t0="); klog_i32(&g_PerfLog, t0);
    klog_str(&g_PerfLog, " t1="); klog_i32(&g_PerfLog, t1);
    klog_str(&g_PerfLog, " t2="); klog_i32(&g_PerfLog, t2);
    klog_str(&g_PerfLog, " peak="); klog_i32(&g_PerfLog, peak);
    klog_str(&g_PerfLog, " zone="); klog_u32(&g_PerfLog, ext->thermal_zone);
    klog_nl(&g_PerfLog);

    static const char *const names[4] = { "L3", "D0_Silver", "D1_Gold", "D2_Prime" };
    for (uint32_t d = 0; d < 4U; d++) {
        ULONG en = ext->epss_va[d] ? (mmio_read32(ext->epss_va[d], EPSS_REG_ENABLE) & 1U) : 0U;
        ULONG cur_mhz = 0U;
        if (ext->epss_va[d] && d > 0U && en) {
            cur_mhz = ((mmio_read32(ext->epss_va[d], EPSS_REG_DOMAIN_STATE) & 0xFFU) * EPSS_XO_KHZ) / 1000U;
        }
        ULONG voted_mhz = (ext->lut_count[d] > 0U) ? (ext->lut_khz[d][ext->current_level[d]] / 1000U) : 0U;
        klog_str(&g_PerfLog, "EPSS "); klog_str(&g_PerfLog, names[d]);
        klog_str(&g_PerfLog, ": en="); klog_u32(&g_PerfLog, en);
        klog_str(&g_PerfLog, " luts="); klog_u32(&g_PerfLog, ext->lut_count[d]);
        klog_str(&g_PerfLog, " vote_idx="); klog_u32(&g_PerfLog, ext->current_level[d]);
        klog_str(&g_PerfLog, " vote_mhz="); klog_u32(&g_PerfLog, voted_mhz);
        klog_str(&g_PerfLog, " state_mhz="); klog_u32(&g_PerfLog, cur_mhz);
        klog_nl(&g_PerfLog);
    }
    klog_flush(&g_PerfLog, g_PerfLogPath);
}

static void perf_cleanup_hw(PERF_EXT *ext) {
    ext->started = FALSE;
    __atomic_store_n(&ext->stopping, 1, __ATOMIC_RELEASE);
    if (ext->wdt_thread_obj) {
        LARGE_INTEGER to; to.QuadPart = -20000000LL;
        (void)KeWaitForSingleObject(ext->wdt_thread_obj, Executive, KernelMode, FALSE, &to);
        ObDereferenceObject(ext->wdt_thread_obj);
        ext->wdt_thread_obj = NULL;
    }
    for (uint32_t i = 0; i < 4; i++) {
        if (ext->epss_va[i]) { MmUnmapIoSpace((PVOID)ext->epss_va[i], SM8550_SZ_EPSS_DOMAIN); ext->epss_va[i] = NULL; }
    }
    for (uint32_t i = 0; i < 3; i++) {
        if (ext->tsens_va[i]) { MmUnmapIoSpace((PVOID)ext->tsens_va[i], SM8550_SZ_TSENS_TM); ext->tsens_va[i] = NULL; }
    }
}

static NTSTATUS PerfPower(PDEVICE_OBJECT Dev, PIRP Irp) {
    PERF_EXT *ext = (PERF_EXT *)Dev->DeviceExtension;
    PoStartNextPowerIrp(Irp);
    IoSkipCurrentIrpStackLocation(Irp);
    return PoCallDriver(ext->lower_dev, Irp);
}

static NTSTATUS PerfSysCtrl(PDEVICE_OBJECT Dev, PIRP Irp) {
    PERF_EXT *ext = (PERF_EXT *)Dev->DeviceExtension;
    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(ext->lower_dev, Irp);
}

static NTSTATUS PerfPnp(PDEVICE_OBJECT Dev, PIRP Irp) {
    PERF_EXT *ext = (PERF_EXT *)Dev->DeviceExtension;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    UCHAR minor = sl->MinorFunction;

    if (minor == IRP_MN_START_DEVICE) {
        NTSTATUS st = STATUS_INSUFFICIENT_RESOURCES;
        if (IoForwardIrpSynchronously(ext->lower_dev, Irp)) {
            st = Irp->IoStatus.Status;
            if (NT_SUCCESS(st) && !ext->started) {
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
                for (uint32_t d = 0; d < 4U; d++) {
                    if (ext->lut_count[d] > 0U) vote_epss_level(ext, d, ext->best_non_turbo[d]);
                }
                ext->started = TRUE;
                __atomic_store_n(&ext->stopping, 0, __ATOMIC_RELEASE);
                (void)sm8550_wdt_reload_60s(ext);
                ext->wdt_ping_cnt = 1U;
                HANDLE hWdt = NULL;
                if (NT_SUCCESS(PsCreateSystemThread(&hWdt, 0x1FFFFFU, NULL, NULL, NULL, PerfWdtPingThread, ext))) {
                    (void)ObReferenceObjectByHandle(hWdt, 0x1FFFFFU, NULL, KernelMode, &ext->wdt_thread_obj, NULL);
                    ZwClose(hWdt);
                }
                sample_and_log(ext);
            }
        }
        Irp->IoStatus.Status = st;
        Irp->IoStatus.Information = 0;
        IoCompleteRequest(Irp, IO_NO_INCREMENT);
        return st;
    }
    if (minor == IRP_MN_REMOVE_DEVICE) {
        perf_cleanup_hw(ext);
        IoDeleteSymbolicLink(&g_SymLink);
        PDEVICE_OBJECT lower = ext->lower_dev;
        Irp->IoStatus.Status = STATUS_SUCCESS;
        IoSkipCurrentIrpStackLocation(Irp);
        NTSTATUS st = IoCallDriver(lower, Irp);
        IoDetachDevice(lower);
        IoDeleteDevice(Dev);
        return st;
    }
    if (minor == IRP_MN_STOP_DEVICE || minor == IRP_MN_SURPRISE_REMOVAL) {
        perf_cleanup_hw(ext);
        Irp->IoStatus.Status = STATUS_SUCCESS;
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
            sample_and_log(ext);
            PERF_STATUS_OUT *o = (PERF_STATUS_OUT *)Irp->AssociatedIrp.SystemBuffer;
            o->max_temp_mc = ext->max_temp_mc;
            o->thermal_zone = ext->thermal_zone;
            for (uint32_t d = 0; d < 4; d++) {
                o->lut_count[d] = ext->lut_count[d];
                o->current_level[d] = ext->current_level[d];
                o->current_freq_khz[d] = ext->lut_count[d] ? ext->lut_khz[d][ext->current_level[d]] : 0U;
            }
            info = sizeof(PERF_STATUS_OUT);
        } else if (code == IOCTL_PERF_SET_CEILING && in_len >= sizeof(ULONG) && Irp->AssociatedIrp.SystemBuffer) {
            ULONG pct = *(ULONG *)Irp->AssociatedIrp.SystemBuffer;
            if (pct > 100U) pct = 100U;
            for (uint32_t d = 0; d < 4U; d++) {
                if (ext->lut_count[d] > 0U) {
                    ULONG idx = (ext->best_non_turbo[d] * pct) / 100U;
                    vote_epss_level(ext, d, idx);
                }
            }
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
    fdo->Flags |= DO_POWER_PAGABLE;
    fdo->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
}

static VOID PerfUnload(PDRIVER_OBJECT DriverObject) { (void)DriverObject; }

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    (void)RegistryPath;
    DriverObject->DriverUnload = PerfUnload;
    DriverObject->DriverExtension->AddDevice = PerfAddDevice;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) DriverObject->MajorFunction[i] = PerfDispatch;
    DriverObject->MajorFunction[IRP_MJ_POWER] = PerfPower;
    DriverObject->MajorFunction[IRP_MJ_SYSTEM_CONTROL] = PerfSysCtrl;
    DriverObject->MajorFunction[IRP_MJ_PNP] = PerfPnp;
    return STATUS_SUCCESS;
}
