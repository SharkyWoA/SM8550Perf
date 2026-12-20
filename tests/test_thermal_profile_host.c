#include <assert.h>
#include <stdio.h>
#include "../src/sm8550_thermal_policy.h"

static void test_profile(uint32_t id, int32_t trip0, int32_t trip1, int32_t hyst) {
    const CPU_THERMAL_PROFILE *p = cpu_thermal_profile(id);
    assert(p->trip0_mc == trip0 && p->trip1_mc == trip1 && p->trip1_mc <= 105000);
    assert(p->hyst_mc == hyst);

    CPU_TZ_STATE st = {0};
    cpu_thermal_step(&st, id, trip0 - 1, 0, 12);
    assert(!st.trip0_active && !st.trip1_active && st.target0 == THERMAL_NO_TARGET);
    cpu_thermal_step(&st, id, trip0, 0, 12);
    assert(st.trip0_active && st.target0 == 1);
    cpu_thermal_step(&st, id, trip0 - hyst, 1, 12);
    assert(st.trip0_active && st.target0 == 1);
    cpu_thermal_step(&st, id, trip0 - hyst - 1, 1, 12);
    assert(!st.trip0_active && st.target0 == THERMAL_NO_TARGET);

    for (int32_t best = 1; best < 40; ++best) {
        cpu_thermal_step(&st, id, trip1 - 1, 0, best);
        assert(st.trip0_active && !st.trip1_active);
        for (int32_t cool = 0; cool <= best; ++cool) {
            cpu_thermal_step(&st, id, trip1, cool, best);
            assert(st.trip1_active && st.target1 == (cool < best ? cool + 1 : best));
        }
        cpu_thermal_step(&st, id, trip1 - hyst, best, best);
        assert(st.trip1_active && st.target1 == best);
        cpu_thermal_step(&st, id, trip1 - hyst - 1, best, best);
        assert(!st.trip1_active && st.trip0_active);
        assert(st.target1 == (best > 1 ? best - 1 : THERMAL_NO_TARGET));
    }
}

static void test_switch(void) {
    CPU_TZ_STATE st = {0};
    cpu_thermal_step(&st, 0, 98000, 0, 10);
    assert(st.trip1_active);
    /* Both temperatures lie inside the new hysteresis bands. */
    cpu_thermal_step(&st, 1, 98000, 1, 10);
    assert(st.trip0_active && !st.trip1_active && st.target1 == THERMAL_NO_TARGET);
    cpu_thermal_step(&st, 2, 98000, 2, 10);
    assert(!st.trip0_active && !st.trip1_active && st.target0 == THERMAL_NO_TARGET);
    cpu_thermal_step(&st, 0, 98000, 0, 10);
    assert(st.trip0_active && st.trip1_active && st.target1 == 1);
    cpu_thermal_step(&st, 2, 105000, 10, 10);
    assert(st.trip1_active && st.target1 == 10);
    cpu_thermal_step(&st, UINT32_MAX, 96000, 10, 10);
    assert(st.profile == 0 && st.trip1_active && st.target1 == 10);
}

int main(void) {
    test_profile(0, 90000, 95000, 2000);
    test_profile(1, 95000, 100000, 3000);
    test_profile(2, 100000, 105000, 4000);
    test_profile(3, 90000, 95000, 2000);
    test_profile(UINT32_MAX, 90000, 95000, 2000);
    test_switch();
    puts("CPU thermal profiles passed");
    return 0;
}
