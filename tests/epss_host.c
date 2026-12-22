#include <assert.h>
#include <stdint.h>
#include <stdio.h>
typedef uint32_t ULONG, BOOLEAN, KIRQL;
#define TRUE 1
#define FALSE 0
#include "sm8550_thermal_policy.h"
#define EPSS_XO_KHZ 19200U
#define EPSS_GPLL_HALF_KHZ 300000U
#define EPSS_REG_DCVS_CTRL 0xb0U
#define EPSS_REG_ENABLE 0U
#define EPSS_REG_LUT_BASE 0x100U
#define EPSS_REG_LUT_ROW_SIZE 4U
#define EPSS_MAX_LUT_ENTRIES 40U
#define EPSS_REG_DOMAIN_STATE 0x20U
#define EPSS_REG_PERF_STATE 0x320U
#define EPSS_REG_L3_VOTE 0x90U
static const unsigned g_DomainCpus[4]={1,3,4,1};
static ULONG hw, mult, reads, writes, last, irq_reads;
static const ULONG rows[] = {0x4005001f,0x4005009a,0x400100a6,0x400100a6};
static KIRQL KeAcquireSpinLockRaiseToDpc(ULONG *l) {assert(!*l);return ++*l;}
static void KeReleaseSpinLock(ULONG *l,KIRQL irql){assert(*l==1 && irql==1);--*l;}
static ULONG mmio_read32(volatile void *p,ULONG off){
    assert(p);
    if (off==0 || off==0xb0) return 1;
    if (off>=0x100 && off<0x110 && !(off%4)) return rows[(off-0x100)/4];
    if (off==0x30c) { irq_reads++; return 4; }
    assert(p && (off==0x20 || off==0x320));reads++;return off==0x320?hw:mult;
}
static void mmio_write32(volatile void *p,ULONG off,ULONG val){assert(p && off==0x320);writes++;last=val;}
/* TYPES */
typedef struct {
    ULONG lut_count[4],lut_khz[4][40],best_requestable[4],per_core_dcvs[4],current_level[4];
    ULONG pending_idx[4],retried[4],vote_lock,cluster_cool_st[4],prime_cap_khz,user_ceiling_pct;
    ULONG thermal_zone,thermal_profile,in_standby,display_off,stopping,lmh_hw_khz[4];
    int32_t cluster_temp_mc[4],max_temp_mc;
    volatile void *epss_va[4];
    EPSS_REPORT report;
#ifdef IOCTL_PERF_GET_LUT
    EPSS_DETAILS details;
    ULONG sample_irq;
#endif
} PERF_EXT;
/* DRV */
static void test_table(void) {
    PERF_EXT e={0};
    for (unsigned i=0;i<4;i++) e.epss_va[i]=&e;
    discover_epss_luts(&e);
    /* The highest Prime row is boost-marked and remains requestable. */
    assert(e.lut_count[3]==3 && e.best_requestable[3]==2 && e.lut_khz[3][2]==3187200);
    assert(compute_domain_max_idx(&e,3,100)==2);
    assert(irq_reads==0 && writes==0);
#ifdef IOCTL_PERF_GET_LUT
    EPSS_DETAIL *p=&e.details.cpu[2];
    assert(p->per_core==1 && p->count==3 && p->raw[2]==rows[2] && p->raw[3]==0);
    assert(!epss_take_sample(&e));
    e.user_ceiling_pct=100; e.current_level[3]=hw=2; mult=154;
    observe_epss(&e,3,2,100,FALSE);
    assert(!p->sample.sequence && !irq_reads);
    assert(epss_request_sample(&e) && epss_request_sample(&e));
    assert(epss_take_sample(&e) && !epss_take_sample(&e));
    observe_epss(&e,3,2,100,TRUE);
    assert(irq_reads==1 && !writes && p->intr_status==4 && p->domain_state==154);
    assert(p->sample.sequence==2 && p->sample.domain_khz==2956800 && p->ceiling_khz==3187200);
    e.in_standby=1; assert(!epss_request_sample(&e));
    observe_epss(&e,3,2,100,TRUE); assert(irq_reads==1);
    e.in_standby=0;assert(epss_request_sample(&e));e.stopping=1;
    assert(!epss_take_sample(&e));e.stopping=0;assert(!epss_take_sample(&e));
    puts("PASS: cached LUT, terminal row, one-shot IRQ status, idle, stop, no writes");
#endif
}
#ifdef IOCTL_PERF_GET_LUT
#define observe_epss(e,d,t,b) observe_epss(e,d,t,b,FALSE)
#endif
static void test_profile_retry(ULONG profile, int32_t trip0) {
    PERF_EXT e={0};
    e.epss_va[3]=&e; e.lut_count[3]=3; e.best_requestable[3]=2;
    e.lut_khz[3][0]=595200; e.lut_khz[3][1]=2956800; e.lut_khz[3][2]=3187200;
    e.user_ceiling_pct=100; e.thermal_profile=profile;
    e.current_level[3]=2; hw=1; mult=154;
    e.cluster_temp_mc[3]=e.max_temp_mc=trip0;
    unsigned before=writes;
    for(int i=0;i<3;i++) observe_epss(&e,3,2,100);
    assert(writes==before && !e.report.cpu[2].retries);
    e.cluster_temp_mc[3]=e.max_temp_mc=trip0-1;
    for(int i=0;i<3;i++) observe_epss(&e,3,2,100);
    assert(writes==before+1 && last==2 && e.report.cpu[2].retries==1);
}
int main(void){
    test_table();
    PERF_EXT e={0}; e.epss_va[3]=&e; e.lut_count[3]=21;e.best_requestable[3]=20;
    e.lut_khz[3][0]=595200;e.lut_khz[3][19]=2956800;e.lut_khz[3][20]=3187200;
    e.user_ceiling_pct=100;e.cluster_temp_mc[3]=e.max_temp_mc=62000;
    assert(compute_domain_max_idx(&e,3,100)==20);
    EPSS_OBSERVATION *o=&e.report.cpu[2];vote_epss_level(&e,3,20);assert(writes==1 && last==20);
    hw=20;mult=154;
    for(int i=0;i<40;i++)observe_epss(&e,3,20,100);
    assert(o->domain_khz==2956800 && o->readback_khz==3187200 && !o->retries && writes==1);
    mult=166;observe_epss(&e,3,20,100);assert(o->max_seen_khz==3187200 && o->max_request_samples==41);
    hw=19;mult=154;observe_epss(&e,3,20,100);assert(writes==1);
    hw=20;observe_epss(&e,3,20,100);hw=19;observe_epss(&e,3,20,100);assert(writes==1);
    for(int i=0;i<100;i++)observe_epss(&e,3,20,100);
    assert(writes==2 && o->retries==1 && last==20);
    vote_epss_level(&e,3,19);vote_epss_level(&e,3,20);
    for(int i=0;i<3;i++){
        e.prime_cap_khz=2956800;observe_epss(&e,3,20,100);
    }
    e.prime_cap_khz=0;
    #define BLOCK(field,v) do { e.field=v;for(int i=0;i<3;i++)observe_epss(&e,3,20,100);e.field=0; }while(0)
    BLOCK(thermal_zone,1);BLOCK(cluster_cool_st[3],1);BLOCK(max_temp_mc,90000);e.max_temp_mc=62000;
    BLOCK(user_ceiling_pct,99);e.user_ceiling_pct=100;
    for(int i=0;i<3;i++)observe_epss(&e,3,20,75);
    for(int i=0;i<3;i++)observe_epss(&e,3,19,100);
    hw=0xffffffffU;for(int i=0;i<3;i++)observe_epss(&e,3,20,100);assert(!o->readback_khz);
    mult=255;hw=19;for(int i=0;i<3;i++)observe_epss(&e,3,20,100);assert(!o->domain_khz);
    assert(writes==4);mult=154;unsigned r=reads;
    BLOCK(display_off,1);BLOCK(in_standby,1);BLOCK(stopping,1);
    e.display_off=1;vote_epss_level(&e,3,20);assert(writes==4 && reads==r);
    vote_epss_level(&e,3,0);assert(!last && writes==5 && e.vote_lock==0);
    test_profile_retry(0,90000);
    test_profile_retry(1,95000);
    test_profile_retry(2,100000);
    test_profile_retry(UINT32_MAX,90000);
    puts("PASS: profile retry guards at 90/95/100 C and invalid profile fallback");
    puts("PASS: peak, clamp, transient, single retry, caps, thermal, idle, invalid reads, park");
}
