/**
 * @file power_limits.h
 * @brief State-of-power: how much current the pack may deliver / accept now.
 */
#ifndef POWER_LIMITS_H
#define POWER_LIMITS_H

#include <stdint.h>

typedef struct {
    float i_dis;   /* rate-limited outputs */
    float i_chg;
} power_limits_t;

void power_limits_init(power_limits_t *pl);
/** Computes limits from the weakest cell; charge_soc_cap limits charging (ISC warning). */
void power_limits_step(power_limits_t *pl, float v_min, float v_max, float soc_min, float soc_max,
                       float t_min, float t_max, float charge_soc_cap, uint8_t allowed, float dt);

#endif /* POWER_LIMITS_H */
