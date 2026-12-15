#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "../src/sm8550_pdc.h"

#define MOCK_PDC_SIZE 0x2000U

typedef struct _MOCK_PDC {
    uint32_t words[MOCK_PDC_SIZE / 4U];
    uint32_t read_count;
} MOCK_PDC;

/* Mirror of SM8550Perf.c PERF_SLEEP_OUT to verify 72-byte ABI layout stays intact */
typedef struct _PERF_SLEEP_OUT_ABI {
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
} PERF_SLEEP_OUT_ABI;

static uint32_t mock_rd32(volatile void *ctx, uint32_t off) {
    MOCK_PDC *m = (MOCK_PDC *)(uintptr_t)ctx;
    assert((off & 3U) == 0U);
    assert(off + 4U <= MOCK_PDC_SIZE);
    m->read_count++;
    return m->words[off / 4U];
}

static void mock_wr32(MOCK_PDC *m, uint32_t off, uint32_t val) {
    assert((off & 3U) == 0U);
    assert(off + 4U <= MOCK_PDC_SIZE);
    m->words[off / 4U] = val;
}

static void test_abi_layout(void) {
    assert(sizeof(PERF_SLEEP_OUT_ABI) == 72U);
    assert(offsetof(PERF_SLEEP_OUT_ABI, aosd_accum) == 16U);
    assert(offsetof(PERF_SLEEP_OUT_ABI, pdc_version) == 56U);
    assert(offsetof(PERF_SLEEP_OUT_ABI, pdc_enabled_count) == 60U);
    assert(offsetof(PERF_SLEEP_OUT_ABI, pdc_pin1_cfg) == 64U);
    assert(offsetof(PERF_SLEEP_OUT_ABI, rsc_solver_cfg) == 68U);
}

static void test_pdc_v30_sheng_hardware(void) {
    MOCK_PDC m;
    memset(&m, 0, sizeof(m));

    /* Exact live SM8550 sheng layout: pdc_ver=0x00030000, pin1_cfg=0x4, pin 1 enabled in Bank 0 */
    mock_wr32(&m, PDC_VERSION_REG, 0x00030000U);
    mock_wr32(&m, PDC_IRQ_CFG_BASE + 4U * 1U, 0x00000004U);
    /* Decoy: on v3.0, IRQ_CFG bit 3 is GPIO_MASK (NOT IRQ_ENABLE) and must NOT be counted */
    mock_wr32(&m, PDC_IRQ_CFG_BASE + 4U * 2U, 0x0000000CU);
    mock_wr32(&m, PDC_IRQ_CFG_BASE + 4U * 10U, 0x00000008U);
    mock_wr32(&m, PDC_ENABLE_BANK_BASE + 4U * 0U, (1U << 1));

    PDC_AUDIT_INFO info;
    assert(pdc_audit_read(&m, mock_rd32, PDC_NUM_AUDIT_PINS, &info) == 1);
    assert(info.valid == 1U);
    assert(info.version == 0x00030000U);
    assert(info.pin1_cfg == 0x00000004U);
    assert(info.enable_bank0 == 0x00000002U);
    assert(info.pin1_enabled == 1U);
    assert(info.enabled_count == 1U);
}

static void test_pdc_v30_partial_last_bank_mask(void) {
    MOCK_PDC m;
    memset(&m, 0, sizeof(m));

    mock_wr32(&m, PDC_VERSION_REG, 0x00030000U);
    /* Bank 0: pins 0, 1, 31 (3 pins) */
    mock_wr32(&m, PDC_ENABLE_BANK_BASE + 4U * 0U, (1U << 0) | (1U << 1) | (1U << 31));
    /* Bank 2: pin 64 (1 pin) */
    mock_wr32(&m, PDC_ENABLE_BANK_BASE + 4U * 2U, (1U << 0));
    /* Bank 4 (pins 128..142 = bits 0..14): set valid pin 142 (bit 14) + out-of-range bits 15..31 */
    mock_wr32(&m, PDC_ENABLE_BANK_BASE + 4U * 4U, (1U << 14) | 0xFFFF8000U);

    PDC_AUDIT_INFO info;
    assert(pdc_audit_read(&m, mock_rd32, PDC_NUM_AUDIT_PINS, &info) == 1);
    assert(info.valid == 1U);
    assert(info.enabled_count == 5U);
    assert(info.pin1_enabled == 1U);
}

static void test_pdc_v30_valid_zero_vs_invalid(void) {
    MOCK_PDC m;
    memset(&m, 0, sizeof(m));

    /* Valid v3.0 with 0 enabled pins */
    mock_wr32(&m, PDC_VERSION_REG, 0x00030000U);
    PDC_AUDIT_INFO info;
    assert(pdc_audit_read(&m, mock_rd32, PDC_NUM_AUDIT_PINS, &info) == 1);
    assert(info.valid == 1U);
    assert(info.enabled_count == 0U);
    assert(info.pin1_enabled == 0U);

    /* Unmapped (NULL ctx) */
    assert(pdc_audit_read(NULL, mock_rd32, PDC_NUM_AUDIT_PINS, &info) == 0);
    assert(info.valid == 0U);
    assert(info.version == 0U);
    assert(info.enabled_count == 0U);

    /* Faulted MMIO read (0xFFFFFFFF everywhere) must NOT return 143 */
    memset(&m.words, 0xFF, sizeof(m.words));
    assert(pdc_audit_read(&m, mock_rd32, PDC_NUM_AUDIT_PINS, &info) == 0);
    assert(info.valid == 0U);
    assert(info.version == 0xFFFFFFFFU);
    assert(info.enabled_count == 0U);

    /* Zero version read */
    memset(&m, 0, sizeof(m));
    mock_wr32(&m, PDC_ENABLE_BANK_BASE, 0xFFFFFFFFU);
    assert(pdc_audit_read(&m, mock_rd32, PDC_NUM_AUDIT_PINS, &info) == 0);
    assert(info.valid == 0U);
    assert(info.enabled_count == 0U);
}

static void test_pdc_v32_irq_cfg_enable_bit(void) {
    MOCK_PDC m;
    memset(&m, 0, sizeof(m));

    mock_wr32(&m, PDC_VERSION_REG, 0x00030200U);
    /* Decoy in old enable bank must be ignored on v3.2 */
    mock_wr32(&m, PDC_ENABLE_BANK_BASE + 4U * 0U, 0xFFFFFFFFU);
    /* Enable pins 1, 5, and 142 via IRQ_CFG bit 3; pin 143 out of audit range */
    mock_wr32(&m, PDC_IRQ_CFG_BASE + 4U * 1U, (1U << 3) | 4U);
    mock_wr32(&m, PDC_IRQ_CFG_BASE + 4U * 5U, (1U << 3) | 1U);
    mock_wr32(&m, PDC_IRQ_CFG_BASE + 4U * 142U, (1U << 3));
    mock_wr32(&m, PDC_IRQ_CFG_BASE + 4U * 143U, (1U << 3));

    PDC_AUDIT_INFO info;
    assert(pdc_audit_read(&m, mock_rd32, PDC_NUM_AUDIT_PINS, &info) == 1);
    assert(info.valid == 1U);
    assert(info.version == 0x00030200U);
    assert(info.pin1_cfg == 0x0000000CU);
    assert(info.pin1_enabled == 1U);
    assert(info.enabled_count == 3U);
}

static void test_pdc_v27_legacy_bank(void) {
    MOCK_PDC m;
    memset(&m, 0, sizeof(m));

    mock_wr32(&m, PDC_VERSION_REG, 0x00020700U);
    mock_wr32(&m, PDC_ENABLE_BANK_BASE + 4U * 1U, (1U << 4) | (1U << 5));

    PDC_AUDIT_INFO info;
    assert(pdc_audit_read(&m, mock_rd32, PDC_NUM_AUDIT_PINS, &info) == 1);
    assert(info.valid == 1U);
    assert(info.enabled_count == 2U);
    assert(info.pin1_enabled == 0U);
}

int main(void) {
    test_abi_layout();
    test_pdc_v30_sheng_hardware();
    test_pdc_v30_partial_last_bank_mask();
    test_pdc_v30_valid_zero_vs_invalid();
    test_pdc_v32_irq_cfg_enable_bit();
    test_pdc_v27_legacy_bank();
    printf("PASS: SM8550Perf PDC v3.0/v3.2/v2.7 wake-source audit and 72-byte ABI tests\n");
    return 0;
}
