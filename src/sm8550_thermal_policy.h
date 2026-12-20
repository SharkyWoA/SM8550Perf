#pragma once

#include <stdint.h>

#define THERMAL_NO_TARGET (-1)

typedef struct {
    int32_t trip0_mc;
    int32_t trip1_mc;
    int32_t hyst_mc;
} CPU_THERMAL_PROFILE;

typedef struct {
    int32_t prev_mc;
    uint8_t init;
    uint8_t trip0_active;
    uint8_t trip1_active;
    uint8_t profile;
    int32_t target0;
    int32_t target1;
} CPU_TZ_STATE;

static inline uint32_t cpu_thermal_profile_id(uint32_t profile) {
    return profile <= 2U ? profile : 0U;
}

static inline const CPU_THERMAL_PROFILE *cpu_thermal_profile(uint32_t profile) {
    static const CPU_THERMAL_PROFILE profiles[] = {
        {  90000,  95000, 2000 }, /* Conservative */
        {  95000, 100000, 3000 }, /* Balanced */
        { 100000, 105000, 4000 }, /* Aggressive */
    };
    return &profiles[cpu_thermal_profile_id(profile)];
}

/* Mainline Linux drivers/thermal/gov_step_wise.c get_target_state() with smooth release
 * (steps down by -1 per interval below trip-hyst to prevent 84C<->95C sawtooth, and steps up
 * if pegged steady at trip1). */
static inline int32_t stepwise_get_target(int32_t cur_state, int32_t upper, int32_t trend,
                                          uint8_t throttle, uint8_t severe, uint8_t initialized,
                                          int32_t old_target) {
    if (!initialized) {
        if (throttle) {
            int32_t nxt = cur_state + 1;
            return (nxt > upper) ? upper : nxt;
        }
        return THERMAL_NO_TARGET;
    }
    if (throttle) {
        if (trend > 0 || (severe && trend == 0)) {
            int32_t nxt = cur_state + 1;
            return (nxt > upper) ? upper : nxt;
        }
        if (trend < 0) {
            /* Never relax severe trip1 mitigation until temp drops below trip1-hyst. */
            if (severe) {
                return (cur_state > 0) ? cur_state : 1;
            }
            int32_t lo = (upper > 0) ? 1 : 0;
            int32_t nxt = cur_state - 1;
            if (nxt < lo) nxt = lo;
            if (nxt > upper) nxt = upper;
            return nxt;
        }
    } else if (trend <= 0) {
        if (cur_state > 1) return cur_state - 1;
        return THERMAL_NO_TARGET;
    }
    return old_target;
}

/* Per-zone profile tracking also covers sensors skipped due to invalid samples.
 * Recompute both targets on a change, retaining the cluster's current cooling
 * as the starting point for any trip still active at the new thresholds. */
static inline void cpu_thermal_step(CPU_TZ_STATE *st, uint32_t profile, int32_t cur,
                                    int32_t cur_st, int32_t upper) {
    profile = cpu_thermal_profile_id(profile);
    const CPU_THERMAL_PROFILE *p = cpu_thermal_profile(profile);
    uint8_t initialized = st->init && st->profile == profile;
    int32_t trend = (cur > st->prev_mc) - (cur < st->prev_mc);
    st->trip0_active = cur >= p->trip0_mc - (initialized && st->trip0_active ? p->hyst_mc : 0);
    st->trip1_active = cur >= p->trip1_mc - (initialized && st->trip1_active ? p->hyst_mc : 0);
    st->target0 = stepwise_get_target(cur_st, upper, trend, st->trip0_active, 0,
                                      initialized, st->target0);
    st->target1 = stepwise_get_target(cur_st, upper, trend, st->trip1_active, st->trip1_active,
                                      initialized, st->target1);
    st->prev_mc = cur;
    st->profile = (uint8_t)profile;
    st->init = 1;
}
