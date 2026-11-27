/*
 * WinSM8550Perf.c - Qualcomm SM8550 (Kailua) EPSS CPU DVFS & TSENS Thermal Governor
 * Targets Windows 11 ARM64 (cross-compiled with Clang/LLD via WinSM8550Kit).
 */
#include "win_nt_min.h"
#include "sm8550_mmio.h"

#define EPSS_REG_LUT_ROW_SIZE       4U
#define EPSS_REG_PERF_STATE         0x0320U
#define EPSS_REG_LUT_BASE           0x0100U
#define TSENS_STATUS_BASE           0x00A0U
#define TSENS_SENSOR_VALID_BIT      (1U << 21)
#define TSENS_TEMP_MASK             0x00000FFFU

#define PERF_POLL_MS                250LL
#define THERMAL_THROTTLE_MC         82000   /* 82.0 C */
#define THERMAL_CRITICAL_MC         92000   /* 92.0 C */

typedef struct _PERF_STATE {
    volatile void *epss_va[4];   /* L3, Silver, Gold, Gold+ */
    volatile void *tsens0_va;
    volatile void *tsens1_va;
    KEVENT         stop_event;
    PVOID          thread_obj;
    volatile LONG  max_temp_mc;
    volatile ULONG current_level[4];
} PERF_STATE;

static PERF_STATE g_Perf;
static PDEVICE_OBJECT g_DevObj = NULL;
static UNICODE_STRING g_DevName;
static UNICODE_STRING g_SymLink;

static LONG read_tsens_max_mc(volatile void *base, uint32_t count) {
    LONG peak = 25000;
    if (!base) return peak;
    for (uint32_t i = 0; i < count; i++) {
        uint32_t v = mmio_read32(base, TSENS_STATUS_BASE + i * 4U);
        if (!(v & TSENS_SENSOR_VALID_BIT)) continue;
        int32_t raw = (int32_t)(v & TSENS_TEMP_MASK);
        if (raw & 0x800) raw |= ~0xFFF; /* sign-extend 12-bit decidegrees C */
        LONG mc = (LONG)raw * 100;
        if (mc > peak && mc < 130000) peak = mc;
    }
    return peak;
}

static void set_epss_level(uint32_t dom, uint32_t level) {
    if (dom >= 4 || !g_Perf.epss_va[dom]) return;
    mmio_write32(g_Perf.epss_va[dom], EPSS_REG_PERF_STATE, level);
    g_Perf.current_level[dom] = level;
}

static VOID PerfGovernorThread(PVOID Context) {
    (void)Context;
    LARGE_INTEGER delay;
    delay.QuadPart = -(PERF_POLL_MS * 10000LL);

    while (KeWaitForSingleObject(&g_Perf.stop_event, Executive, KernelMode, FALSE, &delay) != STATUS_SUCCESS) {
        LONG t0 = read_tsens_max_mc(g_Perf.tsens0_va, 16);
        LONG t1 = read_tsens_max_mc(g_Perf.tsens1_va, 16);
        LONG peak = (t0 > t1) ? t0 : t1;
        g_Perf.max_temp_mc = peak;

        /* Thermal-aware OPP ceiling across Silver/Gold/Gold+/L3 */
        if (peak >= THERMAL_CRITICAL_MC) {
            set_epss_level(1, 6);
            set_epss_level(2, 6);
            set_epss_level(3, 4);
            set_epss_level(0, 6);
        } else if (peak >= THERMAL_THROTTLE_MC) {
            set_epss_level(1, 10);
            set_epss_level(2, 12);
            set_epss_level(3, 10);
            set_epss_level(0, 10);
        } else {
            /* Nominal high-responsiveness interactive ceiling */
            set_epss_level(1, 14);
            set_epss_level(2, 18);
            set_epss_level(3, 16);
            set_epss_level(0, 14);
        }
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static NTSTATUS PerfDispatch(PDEVICE_OBJECT Dev, PIRP Irp) {
    (void)Dev;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    NTSTATUS st = STATUS_SUCCESS;
    ULONG_PTR info = 0;

    if (sl->MajorFunction == IRP_MJ_DEVICE_CONTROL) {
        if (sl->Parameters.DeviceIoControl.OutputBufferLength >= sizeof(LONG) && Irp->AssociatedIrp.SystemBuffer) {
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
    KeSetEvent(&g_Perf.stop_event, IO_NO_INCREMENT, FALSE);
    if (g_Perf.thread_obj) {
        KeWaitForSingleObject(g_Perf.thread_obj, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(g_Perf.thread_obj);
    }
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

    KeInitializeEvent(&g_Perf.stop_event, NotificationEvent, FALSE);
    HANDLE hThread = NULL;
    st = PsCreateSystemThread(&hThread, 0x001F03FFU, NULL, NULL, NULL, PerfGovernorThread, NULL);
    if (NT_SUCCESS(st)) {
        ObReferenceObjectByHandle(hThread, 0x001F03FFU, NULL, KernelMode, &g_Perf.thread_obj, NULL);
        ZwClose(hThread);
    }
    return STATUS_SUCCESS;
}
