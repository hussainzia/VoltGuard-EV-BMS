/**
 * @file balancing.h
 * @brief Passive cell balancing on estimated SOC.
 */
#ifndef BALANCING_H
#define BALANCING_H

#include <stdint.h>
#include "bms_types.h"

typedef struct {
    uint32_t mask[BMS_BAL_WORDS];
} balancing_t;

void  balancing_init(balancing_t *b);
void  balancing_step(balancing_t *b, const float *soc, const float *temp_c, uint8_t enable);
int   balancing_is_on(const balancing_t *b, uint32_t cell);
/** Bleed current of a cell (A, discharge-positive) for the SOC estimator. */
float balancing_current(const balancing_t *b, uint32_t cell, float cell_v);

#endif /* BALANCING_H */
