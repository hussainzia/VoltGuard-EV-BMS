/**
 * @file protection.c
 * @brief Threshold protection: each condition must persist for its debounce
 *        time before the fault bit is raised (avoids nuisance trips on noise).
 */
#include <string.h>
#include "protection.h"

static float debounce(float *timer, int cond, float dt)
{
    if (cond != 0) {
        *timer += dt;
    } else {
        *timer = 0.0f;
    }
    return *timer;
}

void protection_init(protection_t *p)
{
    (void)memset(p, 0, sizeof(*p));
}

void cell_stats(const bms_inputs_t *in, cell_stats_t *st)
{
    st->v_min = in->cell_v[0];
    st->v_max = in->cell_v[0];
    st->v_min_idx = 0U;
    st->v_max_idx = 0U;
    for (uint16_t i = 1U; i < BMS_NUM_CELLS; i++) {
        if (in->cell_v[i] < st->v_min) {
            st->v_min = in->cell_v[i];
            st->v_min_idx = i;
        }
        if (in->cell_v[i] > st->v_max) {
            st->v_max = in->cell_v[i];
            st->v_max_idx = i;
        }
    }
    st->t_min = in->temp_c[0];
    st->t_max = in->temp_c[0];
    for (uint16_t k = 1U; k < BMS_NUM_TEMPS; k++) {
        if (in->temp_c[k] < st->t_min) {
            st->t_min = in->temp_c[k];
        }
        if (in->temp_c[k] > st->t_max) {
            st->t_max = in->temp_c[k];
        }
    }
}

uint32_t protection_step(protection_t *p, const bms_inputs_t *in, const cell_stats_t *st,
                         float i_dis_limit, float i_chg_limit, uint8_t charging,
                         uint32_t *warnings)
{
    const float dt = in->dt_s;
    const float i = in->pack_current_a;
    uint32_t f = 0U;
    uint32_t w = 0U;

    /* Sensor plausibility first: a broken sense wire must not look like UV. */
    const int vsens = (st->v_min < BMS_CELL_V_PLAUS_MIN_V) || (st->v_max > BMS_CELL_V_PLAUS_MAX_V);
    const int tsens = (st->t_min < BMS_TEMP_PLAUS_MIN_C) || (st->t_max > BMS_TEMP_PLAUS_MAX_C);
    if (debounce(&p->t_vsens, vsens, dt) >= BMS_DEBOUNCE_PLAUS_S) {
        f |= FAULT_CELL_SENSOR;
    }
    if (debounce(&p->t_tsens, tsens, dt) >= BMS_DEBOUNCE_PLAUS_S) {
        f |= FAULT_TEMP_SENSOR;
    }

    float sum = 0.0f;
    for (uint32_t c = 0U; c < BMS_NUM_CELLS; c++) {
        sum += in->cell_v[c];
    }
    const float tol = BMS_PACK_V_PLAUS_TOL * sum;
    const int plaus = (in->pack_voltage_v > (sum + tol)) || (in->pack_voltage_v < (sum - tol));
    if (debounce(&p->t_plaus, plaus, dt) >= BMS_DEBOUNCE_PLAUS_S) {
        f |= FAULT_PACK_V_PLAUS;
    }

    if (vsens == 0) {
        if (debounce(&p->t_ov, st->v_max > BMS_CELL_OV_FAULT_V, dt) >= BMS_DEBOUNCE_V_S) {
            f |= FAULT_CELL_OV;
        }
        if (debounce(&p->t_uv, st->v_min < BMS_CELL_UV_FAULT_V, dt) >= BMS_DEBOUNCE_V_S) {
            f |= FAULT_CELL_UV;
        }
        if (st->v_max > BMS_CELL_OV_WARN_V) {
            w |= WARN_CELL_OV;
        }
        if (st->v_min < BMS_CELL_UV_WARN_V) {
            w |= WARN_CELL_UV;
        }
        /* Conventional imbalance alarm, evaluated only near rest where the
         * spread is not dominated by resistance differences under load. */
        if (((i < 2.0f) && (i > -2.0f)) && ((st->v_max - st->v_min) > BMS_IMBALANCE_WARN_V)) {
            w |= WARN_IMBALANCE;
        }
    }

    if (tsens == 0) {
        if (debounce(&p->t_ot_dis, st->t_max > BMS_TEMP_OT_DIS_FAULT_C, dt) >= BMS_DEBOUNCE_T_S) {
            f |= FAULT_OT_DISCHARGE;
        }
        if (debounce(&p->t_ot_chg, (charging != 0U) && (st->t_max > BMS_TEMP_OT_CHG_FAULT_C), dt) >= BMS_DEBOUNCE_T_S) {
            f |= FAULT_OT_CHARGE;
        }
        if (debounce(&p->t_ut_chg, (charging != 0U) && (st->t_min < BMS_TEMP_UT_CHG_FAULT_C), dt) >= BMS_DEBOUNCE_T_S) {
            f |= FAULT_UT_CHARGE;
        }
        if (debounce(&p->t_ut_dis, st->t_min < BMS_TEMP_UT_DIS_FAULT_C, dt) >= BMS_DEBOUNCE_T_S) {
            f |= FAULT_UT_DISCHARGE;
        }
        if (st->t_max > BMS_TEMP_OT_DIS_WARN_C) {
            w |= WARN_OT;
        }
    }

    const int oc_dis = (i > (BMS_OC_MARGIN * i_dis_limit + 10.0f)) || (i > BMS_OC_ABS_DIS_A);
    const int oc_chg = (-i > (BMS_OC_MARGIN * i_chg_limit + 10.0f)) || (-i > BMS_OC_ABS_CHG_A);
    if (debounce(&p->t_oc_dis, oc_dis, dt) >= BMS_DEBOUNCE_I_S) {
        f |= FAULT_OC_DISCHARGE;
    }
    if (debounce(&p->t_oc_chg, oc_chg, dt) >= BMS_DEBOUNCE_I_S) {
        f |= FAULT_OC_CHARGE;
    }

    *warnings = w;
    return f;
}
