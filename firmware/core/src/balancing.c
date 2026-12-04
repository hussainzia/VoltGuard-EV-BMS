/**
 * @file balancing.c
 * @brief Balance on SOC, not voltage: in the flat part of the OCV curve a few mV
 *        hide several % of SOC. Cells above min + BMS_BAL_START_SOC bleed until
 *        they are within BMS_BAL_STOP_SOC (hysteresis). At most
 *        BMS_BAL_MAX_PER_MODULE resistors per module are on, highest SOC first,
 *        to bound heat; hot modules do not balance.
 */
#include <string.h>
#include "balancing.h"

static void set_bit(uint32_t *m, uint32_t i, int on)
{
    if (on != 0) {
        m[i / 32U] |= ((uint32_t)1U << (i % 32U));
    } else {
        m[i / 32U] &= ~((uint32_t)1U << (i % 32U));
    }
}

int balancing_is_on(const balancing_t *b, uint32_t cell)
{
    return ((b->mask[cell / 32U] >> (cell % 32U)) & 1U) != 0U;
}

void balancing_init(balancing_t *b)
{
    (void)memset(b, 0, sizeof(*b));
}

float balancing_current(const balancing_t *b, uint32_t cell, float cell_v)
{
    return (balancing_is_on(b, cell) != 0) ? (cell_v / BMS_BALANCE_RES_OHM) : 0.0f;
}

void balancing_step(balancing_t *b, const float *soc, const float *temp_c, uint8_t enable)
{
    uint32_t next[BMS_BAL_WORDS];
    (void)memset(next, 0, sizeof(next));
    if (enable == 0U) {
        (void)memcpy(b->mask, next, sizeof(next));
        return;
    }
    float soc_min = soc[0];
    for (uint32_t i = 1U; i < BMS_NUM_CELLS; i++) {
        if (soc[i] < soc_min) {
            soc_min = soc[i];
        }
    }
    for (uint32_t m = 0U; m < BMS_NUM_MODULES; m++) {
        const uint32_t base = m * BMS_CELLS_PER_MODULE;
        const uint32_t t0 = m * 2U;
        if ((temp_c[t0] > BMS_BAL_MAX_TEMP_C) || (temp_c[t0 + 1U] > BMS_BAL_MAX_TEMP_C)) {
            continue;
        }
        /* pick the highest-SOC candidates of this module */
        uint32_t chosen = 0U;
        uint8_t used[BMS_CELLS_PER_MODULE];
        (void)memset(used, 0, sizeof(used));
        while (chosen < BMS_BAL_MAX_PER_MODULE) {
            int32_t best = -1;
            float best_excess = 0.0f;
            for (uint32_t k = 0U; k < BMS_CELLS_PER_MODULE; k++) {
                const uint32_t c = base + k;
                const float excess = soc[c] - soc_min;
                const float thr = (balancing_is_on(b, c) != 0) ? BMS_BAL_STOP_SOC : BMS_BAL_START_SOC;
                if ((used[k] == 0U) && (excess > thr) && (excess > best_excess)) {
                    best = (int32_t)k;
                    best_excess = excess;
                }
            }
            if (best < 0) {
                break;
            }
            used[best] = 1U;
            set_bit(next, base + (uint32_t)best, 1);
            chosen++;
        }
    }
    (void)memcpy(b->mask, next, sizeof(next));
}
