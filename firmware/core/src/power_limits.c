/**
 * @file power_limits.c
 * @brief Current limits from temperature, SOC and voltage headroom.
 *
 * Voltage headroom: with ohmic resistance R0(T), the weakest cell stays above
 * the UV limit while I <= (v_min - V_uv) / R0 (discharge), and the strongest
 * cell stays below OV while I <= (V_ov - v_max) / R0 (charge). The final limit
 * is the minimum of all constraints, then slew-rate limited so the vehicle
 * never sees a step change.
 */
#include "power_limits.h"
#include "bms_config.h"
#include "soc_ekf.h"

static float clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static float lerp_clamped(float x, float x0, float x1, float y0, float y1)
{
    const float t = clampf((x - x0) / (x1 - x0), 0.0f, 1.0f);
    return y0 + t * (y1 - y0);
}

static float slew(float cur, float target, float max_step)
{
    if (target < cur) {
        return target;                       /* reductions apply immediately */
    }
    return (target - cur > max_step) ? (cur + max_step) : target;
}

void power_limits_init(power_limits_t *pl)
{
    pl->i_dis = 0.0f;
    pl->i_chg = 0.0f;
}

void power_limits_step(power_limits_t *pl, float v_min, float v_max, float soc_min, float soc_max,
                       float t_min, float t_max, float charge_soc_cap, uint8_t allowed, float dt)
{
    float dis = BMS_MAX_DIS_CURRENT_A;
    float chg = BMS_MAX_CHG_CURRENT_A;

    /* temperature derating */
    dis *= lerp_clamped(t_max, BMS_TEMP_OT_DIS_WARN_C, BMS_TEMP_OT_DIS_FAULT_C, 1.0f, 0.0f);
    dis *= lerp_clamped(t_min, BMS_TEMP_UT_DIS_FAULT_C, 0.0f, 0.2f, 1.0f);
    chg *= lerp_clamped(t_max, 35.0f, BMS_TEMP_OT_CHG_FAULT_C, 1.0f, 0.0f);
    chg *= lerp_clamped(t_min, BMS_TEMP_UT_CHG_FAULT_C, 15.0f, 0.0f, 1.0f);

    /* SOC derating */
    dis *= lerp_clamped(soc_min, 0.0f, 0.10f, 0.1f, 1.0f);
    chg *= lerp_clamped(soc_max, 0.80f, 1.00f, 1.0f, 0.05f);
    if (soc_max >= charge_soc_cap) {
        chg = 0.0f;
    }

    /* voltage headroom of the weakest / strongest cell */
    const float r0 = soc_ekf_r0(t_min) * 1.5f;   /* include polarisation margin */
    dis = clampf(dis, 0.0f, (v_min - BMS_CELL_UV_FAULT_V) / r0);
    chg = clampf(chg, 0.0f, (BMS_CELL_OV_WARN_V - v_max) / r0);

    if (allowed == 0U) {
        dis = 0.0f;
        chg = 0.0f;
    }
    const float step = BMS_LIMIT_SLEW_A_PER_S * dt;
    pl->i_dis = slew(pl->i_dis, clampf(dis, 0.0f, BMS_MAX_DIS_CURRENT_A), step);
    pl->i_chg = slew(pl->i_chg, clampf(chg, 0.0f, BMS_MAX_CHG_CURRENT_A), step);
}
