#pragma once
/*
 * sm8550_pdc.h - Version-aware Qualcomm PDC wake-source audit helper.
 *
 * Matches mainline Linux drivers/irqchip/qcom-pdc.c and QcomPower/src/ShengKeys.c:
 *   - PDC >= v3.2 (0x00030200): IRQ enable lives in IRQ_CFG[p] bit 3 (0x0110 + 4*p)
 *   - PDC <  v3.2 (e.g. SM8550 PDC v3.0 0x00030000, v2.7 0x00020700):
 *       IRQ enable lives in IRQ_ENABLE_BANK[b] (0x0010 + 4*b, b = p >> 5, bit = p & 31);
 *       IRQ_CFG[p] bit 3 is GPIO_IRQ_MASK, NOT IRQ_ENABLE.
 */
#include <stdint.h>
#include <stddef.h>

#define PDC_VERSION_REG             0x1000U
#define PDC_VERSION_3_2             0x00030200U
#define PDC_ENABLE_BANK_BASE        0x0010U
#define PDC_IRQ_CFG_BASE            0x0110U
#define PDC_IRQ_CFG_V32_ENABLE_BIT  (1U << 3)
#define PDC_NUM_AUDIT_PINS          143U

typedef uint32_t (*PDC_MMIO_READ32_FN)(volatile void *ctx, uint32_t off);

typedef struct _PDC_AUDIT_INFO {
    uint32_t version;
    uint32_t enabled_count;
    uint32_t pin1_cfg;
    uint32_t enable_bank0;
    uint32_t valid;         /* 1 = valid mapped PDC hardware, 0 = unmapped or faulted read */
    uint32_t pin1_enabled;  /* 1 = PDC pin 1 enabled per version-appropriate register */
} PDC_AUDIT_INFO;

static inline uint32_t pdc_popcount32(uint32_t v) {
    uint32_t c = 0U;
    while (v != 0U) {
        v &= (v - 1U);
        c++;
    }
    return c;
}

static inline int pdc_audit_read(volatile void *ctx,
                                 PDC_MMIO_READ32_FN rd32,
                                 uint32_t num_pins,
                                 PDC_AUDIT_INFO *out) {
    if (!out) return 0;
    out->version       = 0U;
    out->enabled_count = 0U;
    out->pin1_cfg      = 0U;
    out->enable_bank0  = 0U;
    out->valid         = 0U;
    out->pin1_enabled  = 0U;

    if (!ctx || !rd32) return 0;

    uint32_t ver = rd32(ctx, PDC_VERSION_REG);
    out->version = ver;
    if (ver == 0U || ver == 0xFFFFFFFFU) {
        return 0;
    }

    if (num_pins > 1U) {
        out->pin1_cfg = rd32(ctx, PDC_IRQ_CFG_BASE + 4U * 1U);
    }

    uint32_t en_cnt = 0U;
    if (ver >= PDC_VERSION_3_2) {
        for (uint32_t p = 0U; p < num_pins; p++) {
            uint32_t cfg = (p == 1U) ? out->pin1_cfg
                                     : rd32(ctx, PDC_IRQ_CFG_BASE + 4U * p);
            if ((cfg & PDC_IRQ_CFG_V32_ENABLE_BIT) != 0U) {
                en_cnt++;
            }
        }
        out->pin1_enabled = (num_pins > 1U &&
                             (out->pin1_cfg & PDC_IRQ_CFG_V32_ENABLE_BIT) != 0U) ? 1U : 0U;
    } else {
        uint32_t num_banks = (num_pins + 31U) >> 5;
        for (uint32_t b = 0U; b < num_banks; b++) {
            uint32_t word = rd32(ctx, PDC_ENABLE_BANK_BASE + 4U * b);
            if (b == 0U) {
                out->enable_bank0 = word;
            }
            uint32_t rem = num_pins - (b << 5);
            if (rem < 32U) {
                word &= ((1U << rem) - 1U);
            }
            en_cnt += pdc_popcount32(word);
        }
        out->pin1_enabled = (num_pins > 1U &&
                             (out->enable_bank0 & (1U << 1)) != 0U) ? 1U : 0U;
    }

    out->enabled_count = en_cnt;
    out->valid         = 1U;
    return 1;
}
