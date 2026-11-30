/*
 * SM8550Perf.c - Qualcomm SM8550 (Kailua) EPSS CPU DVFS, TSENS v2 Thermal Monitor,
 * and S0ix / Modern Standby Deep Sleep Hardware Coordinator for Xiaomi Pad 6S Pro (sheng).
 *
 * Strictly matches verified mainline Linux (qcom-cpufreq-hw.c, tsens-v2.c, qcom_stats.c,
 * qcom-pdc.c, rpmh-rsc.c):
 *   - EPSS L3/Clusters: 0x17D90000..0x17D93000 (enable=0x00, LUT=0x100, vote=0x90/0x320)
 *   - TSENS0..2:        0x0C271000..0x0C273000 (read-only status @ 0xA0+4*n)
 *   - RPMh Sleep Stats: 0x0C3F0000 (+0x48 = aosd, +0x68 = cxsd, +0x88 = ddr; 32B records)
 *   - PDC v3.2:         0x0B220000 (IRQ_CFG @ 0x0110 + 4*n, bit3=IRQ_ENABLE, bit5=GPIO_STS)
 *   - APPS RSC DRV2:    0x17A20000 (tcs-offset=0xD00, DRV_SOLVER_CONFIG @ 0x04)
 *   - Modern Standby:   PoRegisterPowerSettingCallback(GUID_LOW_POWER_EPOCH) drops EPSS
 *                       floors during S0ix DRIPS, audits PDC wake sources, and logs
 *                       before/after AOSD/CXSD/DDR counters + elapsed sleep duration.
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

#define PA_RPMH_STATS               0x0C3F0000ULL
#define SZ_RPMH_STATS               0x0400U
#define RPMH_STATS_OFF              0x0048U /* aosd (0x48), cxsd (0x68), ddr (0x88) */
#define RPMH_RECORD_STRIDE          0x0020U /* struct sleep_stats = 32 bytes */

#define PA_PDC_DRV2                 0x0B220000ULL
#define SZ_PDC_DRV2                 0x2000U
#define PDC_VERSION_REG             0x1000U
#define PDC_IRQ_CFG_BASE            0x0110U
#define PDC_NUM_AUDIT_PINS          143U

#define PA_APPS_RSC_DRV2            0x17A20000ULL
#define SZ_APPS_RSC_DRV2            0x3000U
#define RSC_DRV_SOLVER_CONFIG       0x0004U

#define IOCTL_PERF_GET_STATUS       0x80002000U
#define IOCTL_PERF_SET_CEILING      0x80002004U
#define IOCTL_PERF_GET_SLEEP_STATS  0x80002008U

#define SYS_INFO_PROC_PERF          8U
#define SM8550_MAX_CPUS             8U

typedef struct _SYS_PROC_PERF_INFO {
    int64_t  IdleTime;
    int64_t  KernelTime; /* includes IdleTime on Windows NT */
    int64_t  UserTime;
    int64_t  DpcTime;
    int64_t  InterruptTime;
    uint32_t InterruptCount;
    uint32_t Reserved0;
} SYS_PROC_PERF_INFO;

__declspec(dllimport) NTSTATUS NTAPI ZwQuerySystemInformation(
    ULONG SystemInformationClass,
    PVOID SystemInformation,
    ULONG SystemInformationLength,
    PULONG ReturnLength);

typedef struct _PERF_STATUS_OUT {
    LONG  max_temp_mc;
    ULONG thermal_zone;
    ULONG lut_count[4];
    ULONG current_level[4];
    ULONG current_freq_khz[4];
} PERF_STATUS_OUT;

typedef struct _SLEEP_STAT_REC {
    uint32_t stat_type;
    uint32_t count;
    uint64_t last_entered;
    uint64_t last_exited;
    uint64_t accumulated;
} SLEEP_STAT_REC;

typedef struct _PERF_SLEEP_OUT {
    uint32_t aosd_count;
    uint32_t cxsd_count;
    uint32_t ddr_count;
    uint64_t aosd_accum;
    uint64_t cxsd_accum;
    uint64_t ddr_accum;
    uint32_t standby_entries;
    uint32_t standby_exits;
    uint32_t last_standby_ms;
    uint32_t in_standby;
    uint32_t pdc_version;
    uint32_t pdc_enabled_count;
    uint32_t pdc_pin1_cfg;
    uint32_t rsc_solver_cfg;
} PERF_SLEEP_OUT;

/* GUID_LOW_POWER_EPOCH = {81cd32e0-7833-44f3-8737-7081f38d1f70} */
static const uint8_t kGuidLowPowerEpoch[16] = {
    0xE0, 0x32, 0xCD, 0x81, 0x33, 0x78, 0xF3, 0x44,
    0x87, 0x37, 0x70, 0x81, 0xF3, 0x8D, 0x1F, 0x70
};

typedef struct _PERF_EXT {
    PDEVICE_OBJECT lower_dev;
    PDEVICE_OBJECT pdo;
    volatile void *epss_va[4];   /* L3, Silver, Gold, Prime */
    volatile void *tsens_va[3];  /* TSENS0, TSENS1, TSENS2 */
    volatile void *stats_va;     /* 0x0C3F0000 RPMh sleep stats */
    volatile void *pdc_va;       /* 0x0B220000 PDC v3.2 */
    volatile void *rsc_va;       /* 0x17A20000 apps_rsc DRV2 */
    PVOID          lpe_reg;      /* PoRegisterPowerSettingCallback handle */
    volatile LONG  max_temp_mc;
    volatile ULONG thermal_zone;
    ULONG          lut_count[4];
    ULONG          lut_khz[4][EPSS_MAX_LUT_ENTRIES];
    ULONG          best_non_turbo[4];
    volatile ULONG current_level[4];
    volatile ULONG standby_entries;
    volatile ULONG standby_exits;
    volatile ULONG last_standby_ms;
    volatile LONG  in_standby;
    LONGLONG       standby_enter_qpc;
    uint32_t       enter_aosd;
    uint32_t       enter_cxsd;
    uint32_t       enter_ddr;
    volatile LONG  stopping;
    BOOLEAN        started;
    KEVENT         stop_ev;
    PVOID          thermal_thread;
    volatile ULONG user_ceiling_pct;
    volatile ULONG applied_pct;
    ULONG          cluster_util[4];      /* L3, Silver(0-2), Gold(3-6), Prime(7) */
    LONG           cluster_temp_mc[4];   /* per-cluster TSENS peak (mC) */
    LONG           cluster_prev_mc[4];   /* previous tick for step_wise trend */
    ULONG          cluster_cool_st[4];   /* mainline step_wise cooling state (0..best_non_turbo) */
    SYS_PROC_PERF_INFO prev_perf[SM8550_MAX_CPUS];
    BOOLEAN        prev_perf_valid;
    BOOLEAN        wdt_armed;
    ULONG          wdt_pings;
} PERF_EXT;

/* Gunyah hypervisor hardware watchdog SMC ABI (matches UEFI-sheng BootResetCore.h) */
#define GH_WDT_STATUS_SMC  0x86000006ULL
#define GH_WDT_PING_SMC    0x86000007ULL

static inline uint64_t gunyah_wdt_smc(uint64_t fn, uint64_t *out1) {
    register uint64_t x0 __asm__("x0") = fn;
    register uint64_t x1 __asm__("x1") = 0;
    register uint64_t x2 __asm__("x2") = 0;
    register uint64_t x3 __asm__("x3") = 0;
    __asm__ volatile ("smc #0"
        : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
        :
        : "memory", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
          "x12", "x13", "x14", "x15", "x16", "x17");
    if (out1) *out1 = x1;
    return x0;
}

static UNICODE_STRING g_DevName;
static UNICODE_STRING g_SymLink;
static WINSHENG_KLOG  g_PerfLog;
static WINSHENG_KLOG  g_SleepLog;
static const WCHAR    g_PerfLogPath[]  = L"\\??\\C:\\Users\\Public\\sm8550_perf.log";
static const WCHAR    g_SleepLogPath[] = L"\\??\\C:\\Users\\Public\\sm8550_sleep.log";
static const uint32_t g_DomainCpus[4]  = { 1U, 3U, 4U, 1U };

static inline ULONG epss_lut_khz(uint32_t row) {
    return (row >> 30) ? (EPSS_XO_KHZ * (row & 0xFFU)) : EPSS_GPLL_HALF_KHZ;
}

static void read_rpmh_rec(volatile void *base, uint32_t idx, SLEEP_STAT_REC *out) {
    for (size_t i = 0; i < sizeof(*out); i++) ((uint8_t *)out)[i] = 0;
    if (!base) return;
    uint32_t off = RPMH_STATS_OFF + idx * RPMH_RECORD_STRIDE;
    out->stat_type = mmio_read32(base, off + 0x00U);
    out->count     = mmio_read32(base, off + 0x04U);
    uint64_t lo, hi;
    lo = mmio_read32(base, off + 0x08U); hi = mmio_read32(base, off + 0x0CU);
    out->last_entered = lo | (hi << 32);
    lo = mmio_read32(base, off + 0x10U); hi = mmio_read32(base, off + 0x14U);
    out->last_exited = lo | (hi << 32);
    lo = mmio_read32(base, off + 0x18U); hi = mmio_read32(base, off + 0x1CU);
    out->accumulated = lo | (hi << 32);
}

static void fill_sleep_out(PERF_EXT *ext, PERF_SLEEP_OUT *o) {
    for (size_t i = 0; i < sizeof(*o); i++) ((uint8_t *)o)[i] = 0;
    SLEEP_STAT_REC r[3];
    for (uint32_t i = 0; i < 3U; i++) read_rpmh_rec(ext->stats_va, i, &r[i]);
    o->aosd_count = r[0].count; o->aosd_accum = r[0].accumulated;
    o->cxsd_count = r[1].count; o->cxsd_accum = r[1].accumulated;
    o->ddr_count  = r[2].count; o->ddr_accum  = r[2].accumulated;
    o->standby_entries = ext->standby_entries;
    o->standby_exits   = ext->standby_exits;
    o->last_standby_ms = ext->last_standby_ms;
    o->in_standby      = (uint32_t)__atomic_load_n(&ext->in_standby, __ATOMIC_ACQUIRE);
    if (ext->pdc_va) {
        o->pdc_version  = mmio_read32(ext->pdc_va, PDC_VERSION_REG);
        o->pdc_pin1_cfg = mmio_read32(ext->pdc_va, PDC_IRQ_CFG_BASE + 4U * 1U);
        uint32_t en_cnt = 0;
        for (uint32_t p = 0; p < PDC_NUM_AUDIT_PINS; p++) {
            uint32_t cfg = mmio_read32(ext->pdc_va, PDC_IRQ_CFG_BASE + 4U * p);
            if (cfg & (1U << 3)) en_cnt++;
        }
        o->pdc_enabled_count = en_cnt;
    }
    if (ext->rsc_va) {
        o->rsc_solver_cfg = mmio_read32(ext->rsc_va, RSC_DRV_SOLVER_CONFIG);
    }
}

static void discover_epss_luts(PERF_EXT *ext) {
    for (uint32_t d = 0; d < 4; d++) {
        volatile void *base = ext->epss_va[d];
        ext->lut_count[d] = 0;
        ext->best_non_turbo[d] = 0;
        if (!base) continue;
        if ((mmio_read32(base, EPSS_REG_ENABLE) & 1U) == 0U) continue;
        ULONG prev_khz = 0, best_idx = 0, best_khz = 0;
        for (uint32_t i = 0; i < EPSS_MAX_LUT_ENTRIES; i++) {
            uint32_t row = mmio_read32(base, EPSS_REG_LUT_BASE + i * EPSS_REG_LUT_ROW_SIZE);
            ULONG khz = epss_lut_khz(row);
            if (i > 0 && khz == prev_khz) break;
            ext->lut_khz[d][i] = khz;
            ext->lut_count[d] = i + 1U;
            prev_khz = khz;
            if (d > 0 && (((row >> 16) & 7U) == 1U)) continue;
            if (khz >= best_khz) { best_khz = khz; best_idx = i; }
        }
        ext->best_non_turbo[d] = best_idx;
    }
}

static LONG read_tsens_range_mc(volatile void *base, uint32_t s_lo, uint32_t s_hi) {
    LONG peak = 20000;
    if (!base) return peak;
    for (uint32_t s = s_lo; s <= s_hi && s < 16U; s++) {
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

static LONG read_tsens_max_mc(volatile void *base) {
    return read_tsens_range_mc(base, 0U, 15U);
}

/* Mainline Linux sm8550.dtsi CPU thermal-zones + gov_step_wise.c per-cluster cooling:
 *   D1 Silver (cpu0..2): TSENS1 sensors 1..3
 *   D2 Gold   (cpu3..6): TSENS0 sensors 5..12
 *   D3 Prime  (cpu7):    TSENS0 sensors 13..14
 *   Trips: passive0 = 90000 mC, passive1 = 95000 mC, hysteresis = 2000 mC (88000 mC release). */
static LONG update_cluster_stepwise_thermal(PERF_EXT *ext) {
    LONG t1 = read_tsens_range_mc(ext->tsens_va[1], 1U, 3U);   /* Silver cpu0..2 */
    LONG t2 = read_tsens_range_mc(ext->tsens_va[0], 5U, 12U);  /* Gold cpu3..6 */
    LONG t3 = read_tsens_range_mc(ext->tsens_va[0], 13U, 14U); /* Prime cpu7 */
    LONG t0 = t1;
    if (t2 > t0) t0 = t2;
    if (t3 > t0) t0 = t3;
    LONG temps[4] = { t0, t1, t2, t3 };

    LONG global_peak = t0;
    for (uint32_t t = 0; t < 3U; t++) {
        LONG v = read_tsens_max_mc(ext->tsens_va[t]);
        if (v > global_peak) global_peak = v;
    }

    for (uint32_t d = 0; d < 4U; d++) {
        LONG cur = temps[d];
        LONG prev = (ext->cluster_prev_mc[d] > 0) ? ext->cluster_prev_mc[d] : cur;
        ext->cluster_temp_mc[d] = cur;
        ext->cluster_prev_mc[d] = cur;
        ULONG max_cool = ext->best_non_turbo[d];
        if (cur >= 95000) {
            /* trip-point1 (95C): aggressive step_wise throttle */
            ULONG step = (cur >= 100000) ? 2U : 1U;
            ext->cluster_cool_st[d] = (ext->cluster_cool_st[d] + step < max_cool) ? (ext->cluster_cool_st[d] + step) : max_cool;
        } else if (cur >= 90000) {
            /* trip-point0 (90C): throttle 1 OPP step if rising or stable */
            if (cur >= prev && ext->cluster_cool_st[d] < max_cool) {
                ext->cluster_cool_st[d]++;
            }
        } else if (cur < 88000) {
            /* Below trip0 - hysteresis (90C - 2C = 88C): relax 1 OPP step if dropping or stable */
            if (cur <= prev && ext->cluster_cool_st[d] > 0U) {
                ext->cluster_cool_st[d]--;
            }
        }
    }
    return global_peak;
}

static void vote_epss_level(PERF_EXT *ext, uint32_t domain, ULONG idx) {
    if (domain >= 4U || !ext->epss_va[domain] || ext->lut_count[domain] == 0U) return;
    if (idx >= ext->lut_count[domain]) idx = ext->lut_count[domain] - 1U;
    if (domain == 0U) {
        mmio_write32(ext->epss_va[0], EPSS_REG_L3_VOTE, idx);
    } else {
        uint32_t ncpu = g_DomainCpus[domain];
        for (uint32_t c = 0; c < ncpu; c++) {
            mmio_write32(ext->epss_va[domain], EPSS_REG_PERF_STATE + c * 4U, idx);
        }
    }
    ext->current_level[domain] = idx;
}

static void apply_epss_pct(PERF_EXT *ext, ULONG pct) {
    if (pct > 100U) pct = 100U;
    for (uint32_t d = 0; d < 4U; d++) {
        if (ext->lut_count[d] > 0U) {
            ULONG idx = (ext->best_non_turbo[d] * pct) / 100U;
            vote_epss_level(ext, d, idx);
        }
    }
    ext->applied_pct = pct;
}

static ULONG compute_thermal_zone(ULONG prev_zone, LONG peak_mc) {
    /* Aligned with mainline sm8550.dtsi TSENS0/1/2 passive thermal curve for fanless tablet:
     *   Z0 (<75C): 100% full boost | Z1 (75..81C): 70% | Z2 (82..87C): 50%
     *   Z3 (88..93C): 30%          | Z4 (>=94C): 15% emergency protection */
    ULONG z = prev_zone;
    if (peak_mc >= 94000) {
        z = 4U;
    } else if (peak_mc >= 88000) {
        if (z < 3U || peak_mc < 90000) z = 3U;
    } else if (peak_mc >= 82000) {
        if (z < 2U || peak_mc < 84000) z = 2U;
    } else if (peak_mc >= 75000) {
        if (z < 1U || peak_mc < 78000) z = 1U;
    } else if (peak_mc < 71000) {
        z = 0U;
    } else if (z > 1U) {
        z = 1U;
    }
    return z;
}

static ULONG zone_to_pct(ULONG zone) {
    switch (zone) {
        case 4U: return 15U;
        case 3U: return 30U;
        case 2U: return 50U;
        case 1U: return 70U;
        default: return 100U;
    }
}

/* Sample real per-CPU utilization (Windows NT SystemProcessorPerformanceInformation)
 * and run mainline Linux schedutil (+25% capacity headroom, instant ramp-up, smooth decay)
 * independently across SM8550 EPSS domains: L3(0), Silver(0..2), Gold/Gold+(3..6), Prime(7). */
static void update_schedutil_epss(PERF_EXT *ext, ULONG ceiling_pct) {
    SYS_PROC_PERF_INFO cur[SM8550_MAX_CPUS];
    ULONG ret_len = 0;
    NTSTATUS st = ZwQuerySystemInformation(SYS_INFO_PROC_PERF, cur, sizeof(cur), &ret_len);
    if (st < 0 || ret_len < sizeof(SYS_PROC_PERF_INFO)) {
        apply_epss_pct(ext, ceiling_pct);
        return;
    }
    ULONG ncpu = ret_len / sizeof(SYS_PROC_PERF_INFO);
    if (ncpu > SM8550_MAX_CPUS) ncpu = SM8550_MAX_CPUS;

    if (!ext->prev_perf_valid) {
        for (ULONG c = 0; c < ncpu; c++) ext->prev_perf[c] = cur[c];
        ext->prev_perf_valid = TRUE;
        apply_epss_pct(ext, ceiling_pct);
        return;
    }

    ULONG cpu_u[SM8550_MAX_CPUS];
    for (ULONG c = 0; c < SM8550_MAX_CPUS; c++) cpu_u[c] = 0U;
    for (ULONG c = 0; c < ncpu; c++) {
        int64_t d_idle = cur[c].IdleTime - ext->prev_perf[c].IdleTime;
        int64_t d_tot  = (cur[c].KernelTime - ext->prev_perf[c].KernelTime) +
                         (cur[c].UserTime   - ext->prev_perf[c].UserTime);
        ext->prev_perf[c] = cur[c];
        if (d_tot > 0) {
            int64_t d_busy = (d_tot > d_idle) ? (d_tot - d_idle) : 0;
            ULONG pct = (ULONG)(((uint64_t)d_busy * 100ULL) / (uint64_t)d_tot);
            cpu_u[c] = (pct > 100U) ? 100U : pct;
        }
    }

    /* Aggregate per SM8550 EPSS cluster (mainline sm8550.dtsi):
     *   D1 Silver = max(cpu 0..2), D2 Gold/Gold+ = max(cpu 3..6), D3 Prime = cpu 7, D0 L3 = max(D1..D3) */
    ULONG u1 = cpu_u[0];
    if (cpu_u[1] > u1) u1 = cpu_u[1];
    if (cpu_u[2] > u1) u1 = cpu_u[2];
    ULONG u2 = cpu_u[3];
    for (ULONG c = 4; c <= 6; c++) if (cpu_u[c] > u2) u2 = cpu_u[c];
    ULONG u3 = cpu_u[7];
    ULONG u0 = u1;
    if (u2 > u0) u0 = u2;
    if (u3 > u0) u0 = u3;

    ext->cluster_util[0] = u0;
    ext->cluster_util[1] = u1;
    ext->cluster_util[2] = u2;
    ext->cluster_util[3] = u3;
    ext->applied_pct = ceiling_pct;

    for (uint32_t d = 0; d < 4U; d++) {
        if (ext->lut_count[d] == 0U) continue;
        ULONG best = ext->best_non_turbo[d];
        ULONG cool = ext->cluster_cool_st[d];
        ULONG thermal_max_idx = (cool < best) ? (best - cool) : 0U;
        ULONG user_max_idx = (best * ceiling_pct) / 100U;
        ULONG max_idx = (thermal_max_idx < user_max_idx) ? thermal_max_idx : user_max_idx;

        /* Exact mainline Linux schedutil get_next_freq(): next_khz = max_khz * util * 1.25,
         * then CPUFREQ_RELATION_L (lowest EPSS LUT entry >= next_khz). */
        ULONG max_khz = ext->lut_khz[d][best];
        ULONG next_khz = (ULONG)(((uint64_t)max_khz * (uint64_t)ext->cluster_util[d] * 125ULL) / 10000ULL);
        ULONG target_idx = 0U;
        for (ULONG i = 0U; i <= best && i < ext->lut_count[d]; i++) {
            target_idx = i;
            if (ext->lut_khz[d][i] >= next_khz) break;
        }
        if (target_idx > max_idx) target_idx = max_idx;

        ULONG cur_idx = ext->current_level[d];
        ULONG next_idx = target_idx;
        if (target_idx < cur_idx) {
            /* Smooth rate-limited down-scaling */
            ULONG diff = cur_idx - target_idx;
            ULONG step = (diff + 1U) / 2U;
            next_idx = (cur_idx > step) ? (cur_idx - step) : 0U;
            if (next_idx < target_idx) next_idx = target_idx;
        }
        if (next_idx != cur_idx) {
            vote_epss_level(ext, d, next_idx);
        }
    }
}

static void sample_and_log(PERF_EXT *ext) {
    LONG peak = ext->max_temp_mc ? ext->max_temp_mc : update_cluster_stepwise_thermal(ext);
    ULONG zone = ext->thermal_zone;

    klog_str(&g_PerfLog, "[SM8550Perf] Tmax=");
    klog_u32(&g_PerfLog, (uint32_t)(peak / 1000));
    klog_str(&g_PerfLog, "C cool=");
    klog_u32(&g_PerfLog, ext->cluster_cool_st[1]); klog_str(&g_PerfLog, "/");
    klog_u32(&g_PerfLog, ext->cluster_cool_st[2]); klog_str(&g_PerfLog, "/");
    klog_u32(&g_PerfLog, ext->cluster_cool_st[3]);
    klog_str(&g_PerfLog, " z=");
    klog_u32(&g_PerfLog, zone);
    for (uint32_t d = 0; d < 4U; d++) {
        klog_str(&g_PerfLog, " D");
        klog_u32(&g_PerfLog, d);
        klog_str(&g_PerfLog, "=");
        klog_u32(&g_PerfLog, ext->lut_count[d] ? (ext->lut_khz[d][ext->current_level[d]] / 1000U) : 0U);
        klog_str(&g_PerfLog, "MHz(");
        klog_u32(&g_PerfLog, ext->cluster_util[d]);
        klog_str(&g_PerfLog, "%)");
    }
    if (ext->wdt_armed) {
        klog_str(&g_PerfLog, " wdt=");
        klog_u32(&g_PerfLog, ext->wdt_pings);
    }
    klog_str(&g_PerfLog, "\r\n");
    klog_flush(&g_PerfLog, g_PerfLogPath);
}

static uint32_t gpt_crc32_ieee(const uint8_t *data, uint32_t len) {
    uint32_t crc = 0xFFFFFFFFU;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            uint32_t mask = (uint32_t)-(int32_t)(crc & 1U);
            crc = (crc >> 1) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

static uint32_t gpt_rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t gpt_rd64(const uint8_t *p) {
    return (uint64_t)gpt_rd32(p) | ((uint64_t)gpt_rd32(p + 4) << 32);
}
static void gpt_wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}
static void gpt_wr64(uint8_t *p, uint64_t v) {
    gpt_wr32(p, (uint32_t)(v & 0xFFFFFFFFU));
    gpt_wr32(p + 4, (uint32_t)(v >> 32));
}

/* Guard against Windows 11 26H2 partmgr.sys bug on Xiaomi SM8550 4K-sector UFS LUN 0..5:
 * partmgr.sys rewrites Primary GPT Header PartitionEntryLBA from 2 -> 5 (LUN 0/1/2/3/5)
 * or 2 -> 3 (LUN 4) without moving the entries out of LBA 2, causing Qualcomm XBL to fail
 * Primary GPT CRC32 and drop into 05c6:9008 EDL on reboot.
 * Must be called at PASSIVE_LEVEL (boot, periodic tick, and IRP_MJ_SHUTDOWN). */
__declspec(align(4096)) static uint8_t g_GptBuf[6U * 4096U];
static volatile LONG g_GptLock = 0;

static void perf_repair_ufs_gpt_headers(const char *tag) {
    if (__atomic_exchange_n(&g_GptLock, 1, __ATOMIC_ACQ_REL) != 0) return;
    uint8_t *buf = g_GptBuf;

    uint32_t fixed = 0;
    for (uint32_t idx = 0; idx < 6U; idx++) {
        WCHAR path[40] = L"\\Device\\Harddisk0\\Partition0";
        path[16] = (WCHAR)(L'0' + idx);
        UNICODE_STRING uPath;
        RtlInitUnicodeString(&uPath, path);
        OBJECT_ATTRIBUTES oa;
        oa.Length = sizeof(oa);
        oa.RootDirectory = NULL;
        oa.ObjectName = &uPath;
        oa.Attributes = OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE;
        oa.SecurityDescriptor = NULL;
        oa.SecurityQualityOfService = NULL;

        HANDLE h = NULL;
        IO_STATUS_BLOCK iosb;
        iosb.Status = 0;
        iosb.Information = 0;
        NTSTATUS st = ZwCreateFile(
            &h,
            FILE_READ_DATA | FILE_WRITE_DATA | SYNCHRONIZE,
            &oa, &iosb, NULL,
            FILE_ATTRIBUTE_NORMAL,
            FILE_SHARE_READ | FILE_SHARE_WRITE,
            FILE_OPEN,
            FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE |
            FILE_NO_INTERMEDIATE_BUFFERING | FILE_WRITE_THROUGH,
            NULL, 0);
        if (!NT_SUCCESS(st) || !h) continue;

        LARGE_INTEGER off0;
        off0.QuadPart = 0;
        st = ZwReadFile(h, NULL, NULL, NULL, &iosb, buf, 6U * 4096U, &off0, NULL);
        if (NT_SUCCESS(st) && iosb.Information >= 6U * 4096U) {
            uint8_t *hdr = buf + 4096U;
            if (hdr[0] == 'E' && hdr[1] == 'F' && hdr[2] == 'I' && hdr[3] == ' ' &&
                hdr[4] == 'P' && hdr[5] == 'A' && hdr[6] == 'R' && hdr[7] == 'T') {
                uint32_t hsz   = gpt_rd32(hdr + 12);
                uint64_t pelba = gpt_rd64(hdr + 72);
                uint32_t npe   = gpt_rd32(hdr + 80);
                uint32_t pesz  = gpt_rd32(hdr + 84);
                uint32_t pecrc = gpt_rd32(hdr + 88);
                if (hsz == 92U && pesz == 128U && npe > 0U && npe <= 128U && (npe * pesz) <= 4U * 4096U) {
                    if (pelba != 2ULL && gpt_crc32_ieee(buf + 2U * 4096U, npe * pesz) == pecrc) {
                        gpt_wr64(hdr + 72, 2ULL);
                        gpt_wr32(hdr + 16, 0U);
                        uint32_t new_hcrc = gpt_crc32_ieee(hdr, 92U);
                        gpt_wr32(hdr + 16, new_hcrc);
                        LARGE_INTEGER off1;
                        off1.QuadPart = 4096LL;
                        if (NT_SUCCESS(ZwWriteFile(h, NULL, NULL, NULL, &iosb, hdr, 4096U, &off1, NULL))) {
                            (void)ZwFlushBuffersFile(h, &iosb);
                            fixed++;
                            klog_str(&g_PerfLog, "[GPT-GUARD] ");
                            klog_str(&g_PerfLog, tag);
                            klog_str(&g_PerfLog, " Harddisk");
                            klog_u32(&g_PerfLog, idx);
                            klog_str(&g_PerfLog, " pelba ");
                            klog_u32(&g_PerfLog, (uint32_t)pelba);
                            klog_str(&g_PerfLog, "->2 hcrc=");
                            klog_hex32(&g_PerfLog, new_hcrc);
                            klog_str(&g_PerfLog, "\r\n");
                        }
                    }
                }
            }
        }
        ZwClose(h);
    }
    if (fixed > 0U) {
        klog_flush(&g_PerfLog, g_PerfLogPath);
    }
    __atomic_store_n(&g_GptLock, 0, __ATOMIC_RELEASE);
}

static VOID NTAPI ThermalMonitorThread(PVOID Context) {
    PERF_EXT *ext = (PERF_EXT *)Context;
    LARGE_INTEGER interval;
    interval.QuadPart = -1000000LL; /* 100 ms schedutil + thermal polling tick */
    uint32_t ticks = 0;

    perf_repair_ufs_gpt_headers("BOOT");

    while (__atomic_load_n(&ext->stopping, __ATOMIC_ACQUIRE) == 0) {
        NTSTATUS wt = KeWaitForSingleObject(&ext->stop_ev, 0, 0, FALSE, &interval);
        if (wt == STATUS_SUCCESS || __atomic_load_n(&ext->stopping, __ATOMIC_ACQUIRE) != 0) {
            break;
        }
        ticks++;
        if ((ticks % 100U) == 0U) {
            perf_repair_ufs_gpt_headers("TICK");
        }
        if (ext->wdt_armed && (ticks % 100U) == 0U) {
            /* Pet Gunyah hardware watchdog every 10s when armed by test UEFI */
            (void)gunyah_wdt_smc(GH_WDT_PING_SMC, NULL);
            ext->wdt_pings++;
        }
        if (!ext->started || __atomic_load_n(&ext->in_standby, __ATOMIC_ACQUIRE) != 0) {
            continue;
        }
        ULONG prev_cool = ext->cluster_cool_st[1] + ext->cluster_cool_st[2] + ext->cluster_cool_st[3];
        if ((ticks % 5U) == 1U) { /* Sample per-cluster TSENS0/1/2 + mainline step_wise every 500 ms */
            LONG peak = update_cluster_stepwise_thermal(ext);
            ext->max_temp_mc = peak;
            ext->thermal_zone = compute_thermal_zone(ext->thermal_zone, peak);
        }

        ULONG u_pct = ext->user_ceiling_pct ? ext->user_ceiling_pct : 100U;
        update_schedutil_epss(ext, u_pct);

        ULONG cur_cool = ext->cluster_cool_st[1] + ext->cluster_cool_st[2] + ext->cluster_cool_st[3];
        if ((cur_cool != prev_cool) || (ticks % 100U) == 0U) { /* Log on cooling change or every 10s */
            sample_and_log(ext);
        }
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static void log_sleep_snapshot(PERF_EXT *ext, const char *tag) {
    PERF_SLEEP_OUT o;
    fill_sleep_out(ext, &o);
    klog_str(&g_SleepLog, "[S0ix] ");
    klog_str(&g_SleepLog, tag);
    klog_str(&g_SleepLog, " aosd="); klog_u32(&g_SleepLog, o.aosd_count);
    klog_str(&g_SleepLog, " cxsd="); klog_u32(&g_SleepLog, o.cxsd_count);
    klog_str(&g_SleepLog, " ddr=");  klog_u32(&g_SleepLog, o.ddr_count);
    klog_str(&g_SleepLog, " pdc_en="); klog_u32(&g_SleepLog, o.pdc_enabled_count);
    klog_str(&g_SleepLog, " pin1="); klog_hex32(&g_SleepLog, o.pdc_pin1_cfg);
    klog_str(&g_SleepLog, " rsc="); klog_hex32(&g_SleepLog, o.rsc_solver_cfg);
    klog_str(&g_SleepLog, " last_ms="); klog_u32(&g_SleepLog, o.last_standby_ms);
    klog_str(&g_SleepLog, "\r\n");
    klog_flush(&g_SleepLog, g_SleepLogPath);
}

static NTSTATUS LowPowerEpochCb(const void *SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context) {
    (void)SettingGuid;
    PERF_EXT *ext = (PERF_EXT *)Context;
    if (!ext || !ext->started || !Value || ValueLength < sizeof(ULONG)) return STATUS_SUCCESS;
    ULONG entering = *(const ULONG *)Value;
    LARGE_INTEGER freq;
    LARGE_INTEGER now = KeQueryPerformanceCounter(&freq);
    if (entering) {
        if (__atomic_exchange_n(&ext->in_standby, 1, __ATOMIC_ACQ_REL) == 0) {
            ext->standby_entries++;
            ext->standby_enter_qpc = now.QuadPart;
            PERF_SLEEP_OUT snap;
            fill_sleep_out(ext, &snap);
            ext->enter_aosd = snap.aosd_count;
            ext->enter_cxsd = snap.cxsd_count;
            ext->enter_ddr  = snap.ddr_count;
            /* Drop EPSS floors to minimum (level 0) during Modern Standby */
            for (uint32_t d = 0; d < 4U; d++) {
                if (ext->lut_count[d] > 0U) vote_epss_level(ext, d, 0U);
            }
            log_sleep_snapshot(ext, "ENTER");
        }
    } else {
        if (__atomic_exchange_n(&ext->in_standby, 0, __ATOMIC_ACQ_REL) != 0) {
            ext->standby_exits++;
            if (freq.QuadPart > 0 && now.QuadPart >= ext->standby_enter_qpc) {
                ext->last_standby_ms = (ULONG)(((uint64_t)(now.QuadPart - ext->standby_enter_qpc) * 1000ULL) / (uint64_t)freq.QuadPart);
            }
            /* Restore EPSS respecting active thermal zone on wake */
            {
                ULONG z_pct = zone_to_pct(ext->thermal_zone);
                ULONG u_pct = ext->user_ceiling_pct ? ext->user_ceiling_pct : 100U;
                apply_epss_pct(ext, (z_pct < u_pct) ? z_pct : u_pct);
            }
            log_sleep_snapshot(ext, "EXIT");
        }
    }
    return STATUS_SUCCESS;
}

static void perf_cleanup_hw(PERF_EXT *ext) {
    __atomic_store_n(&ext->stopping, 1, __ATOMIC_RELEASE);
    ext->started = FALSE;
    if (ext->thermal_thread) {
        KeSetEvent(&ext->stop_ev, 0, FALSE);
        KeWaitForSingleObject(ext->thermal_thread, 0, 0, FALSE, NULL);
        ObDereferenceObject(ext->thermal_thread);
        ext->thermal_thread = NULL;
    }
    if (ext->lpe_reg) { PoUnregisterPowerSettingCallback(ext->lpe_reg); ext->lpe_reg = NULL; }
    if (ext->rsc_va)   { MmUnmapIoSpace((PVOID)ext->rsc_va, SZ_APPS_RSC_DRV2); ext->rsc_va = NULL; }
    if (ext->pdc_va)   { MmUnmapIoSpace((PVOID)ext->pdc_va, SZ_PDC_DRV2); ext->pdc_va = NULL; }
    if (ext->stats_va) { MmUnmapIoSpace((PVOID)ext->stats_va, SZ_RPMH_STATS); ext->stats_va = NULL; }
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
                {
                    PHYSICAL_ADDRESS pa;
                    pa.QuadPart = (LONGLONG)PA_RPMH_STATS;
                    ext->stats_va = MmMapIoSpace(pa, SZ_RPMH_STATS, MmNonCached);
                    pa.QuadPart = (LONGLONG)PA_PDC_DRV2;
                    ext->pdc_va = MmMapIoSpace(pa, SZ_PDC_DRV2, MmNonCached);
                    pa.QuadPart = (LONGLONG)PA_APPS_RSC_DRV2;
                    ext->rsc_va = MmMapIoSpace(pa, SZ_APPS_RSC_DRV2, MmNonCached);
                }
                discover_epss_luts(ext);
                ext->user_ceiling_pct = 100U;
                ext->thermal_zone = 0U;
                apply_epss_pct(ext, zone_to_pct(0U));
                {
                    uint64_t wdt_st = 0;
                    uint64_t rc = gunyah_wdt_smc(GH_WDT_STATUS_SMC, &wdt_st);
                    if (rc == 0ULL && (wdt_st & 1ULL) != 0ULL) {
                        ext->wdt_armed = TRUE;
                        (void)gunyah_wdt_smc(GH_WDT_PING_SMC, NULL);
                        ext->wdt_pings = 1U;
                    }
                }
                ext->started = TRUE;
                __atomic_store_n(&ext->stopping, 0, __ATOMIC_RELEASE);
                KeInitializeEvent(&ext->stop_ev, 0 /*NotificationEvent*/, FALSE);
                {
                    HANDLE hThread = NULL;
                    if (NT_SUCCESS(PsCreateSystemThread(&hThread, 0x001F03FFU /*THREAD_ALL_ACCESS*/, NULL, NULL, NULL, ThermalMonitorThread, ext))) {
                        PVOID thObj = NULL;
                        if (NT_SUCCESS(ObReferenceObjectByHandle(hThread, 0x001F03FFU, NULL, 0 /*KernelMode*/, &thObj, NULL))) {
                            ext->thermal_thread = thObj;
                        }
                        ZwClose(hThread);
                    }
                }
                (void)PoRegisterPowerSettingCallback(Dev, kGuidLowPowerEpoch, LowPowerEpochCb, ext, &ext->lpe_reg);
                (void)IoRegisterShutdownNotification(Dev);
                sample_and_log(ext);
                log_sleep_snapshot(ext, "BOOT");
            }
        }
        Irp->IoStatus.Status = st;
        Irp->IoStatus.Information = 0;
        IoCompleteRequest(Irp, IO_NO_INCREMENT);
        return st;
    }
    if (minor == IRP_MN_REMOVE_DEVICE) {
        IoUnregisterShutdownNotification(Dev);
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
        } else if (code == IOCTL_PERF_GET_SLEEP_STATS && out_len >= sizeof(PERF_SLEEP_OUT) && Irp->AssociatedIrp.SystemBuffer) {
            PERF_SLEEP_OUT *o = (PERF_SLEEP_OUT *)Irp->AssociatedIrp.SystemBuffer;
            fill_sleep_out(ext, o);
            info = sizeof(PERF_SLEEP_OUT);
        } else if (code == IOCTL_PERF_SET_CEILING && in_len >= sizeof(ULONG) && Irp->AssociatedIrp.SystemBuffer) {
            ULONG pct = *(ULONG *)Irp->AssociatedIrp.SystemBuffer;
            if (pct > 100U) pct = 100U;
            ext->user_ceiling_pct = pct;
            ULONG z_pct = zone_to_pct(ext->thermal_zone);
            apply_epss_pct(ext, (pct < z_pct) ? pct : z_pct);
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
    RtlInitUnicodeString(&g_DevName, L"\\Device\\SM8550Perf");
    RtlInitUnicodeString(&g_SymLink, L"\\DosDevices\\SM8550Perf");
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

static NTSTATUS PerfShutdown(PDEVICE_OBJECT Dev, PIRP Irp) {
    (void)Dev;
    perf_repair_ufs_gpt_headers("SHUTDOWN");
    Irp->IoStatus.Status = STATUS_SUCCESS;
    Irp->IoStatus.Information = 0;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return STATUS_SUCCESS;
}

static VOID PerfUnload(PDRIVER_OBJECT DriverObject) { (void)DriverObject; }

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    (void)RegistryPath;
    DriverObject->DriverUnload = PerfUnload;
    DriverObject->DriverExtension->AddDevice = PerfAddDevice;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) DriverObject->MajorFunction[i] = PerfDispatch;
    DriverObject->MajorFunction[IRP_MJ_SHUTDOWN] = PerfShutdown;
    DriverObject->MajorFunction[IRP_MJ_POWER] = PerfPower;
    DriverObject->MajorFunction[IRP_MJ_SYSTEM_CONTROL] = PerfSysCtrl;
    DriverObject->MajorFunction[IRP_MJ_PNP] = PerfPnp;
    return STATUS_SUCCESS;
}
