/**
 * @file protection.h
 * @brief Conventional threshold protection with debouncing (the baseline BMS).
 */
#ifndef PROTECTION_H
#define PROTECTION_H

#include <stdint.h>
#include "bms_types.h"

typedef struct {
    float t_ov, t_uv, t_ot_dis, t_ot_chg, t_ut_chg, t_ut_dis;
    float t_oc_dis, t_oc_chg, t_vsens, t_tsens, t_plaus;
} protection_t;

typedef struct {
    float v_min, v_max, t_min, t_max;
    uint16_t v_min_idx, v_max_idx;
} cell_stats_t;

void     protection_init(protection_t *p);
void     cell_stats(const bms_inputs_t *in, cell_stats_t *st);
/** Returns newly detected fault bits; *warnings receives current warning bits. */
uint32_t protection_step(protection_t *p, const bms_inputs_t *in, const cell_stats_t *st,
                         float i_dis_limit, float i_chg_limit, uint8_t charging,
                         uint32_t *warnings);

#endif /* PROTECTION_H */
