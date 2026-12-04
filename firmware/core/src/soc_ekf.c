/**
 * @file soc_ekf.c
 * @brief Extended Kalman filter for cell SOC (see soc_ekf.h for the model).
 */
#include <math.h>
#include "soc_ekf.h"
#include "ocv.h"
#include "bms_config.h"

#define Q_SOC_PER_S   1.0e-9f    /* SOC random walk (current-sensor error)  */
#define Q_V1_PER_S    1.0e-8f    /* V^2/s polarisation model error          */
#define R_MEAS_V2     4.0e-6f    /* (2 mV)^2 AFE accuracy                   */
#define P_FLOOR       1.0e-10f

static float clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

float soc_ekf_r0(float temp_c)
{
    /* Resistance roughly doubles every 23 K below 25 degC (Arrhenius fit). */
    const float t = clampf(temp_c, -30.0f, 60.0f);
    return BMS_CELL_R0_OHM * expf(0.03f * (25.0f - t));
}

void soc_ekf_init(soc_ekf_t *f, float rested_voltage)
{
    f->soc = soc_from_ocv(rested_voltage);
    f->v1 = 0.0f;
    f->p11 = 0.05f * 0.05f;
    f->p12 = 0.0f;
    f->p22 = 1.0e-4f;
    f->innov = 0.0f;
}

void soc_ekf_step(soc_ekf_t *f, float cell_current_a, float cell_voltage_v,
                  float temp_c, float dt_s)
{
    const float dt = clampf(dt_s, 1.0e-3f, 600.0f);
    const float a = expf(-dt / BMS_CELL_TAU1_S);
    const float r0 = soc_ekf_r0(temp_c);
    const float i = cell_current_a;

    /* ---- predict -------------------------------------------------------- */
    f->soc -= (i * dt) / (3600.0f * BMS_CELL_CAPACITY_AH);
    f->v1 = a * f->v1 + BMS_CELL_R1_OHM * (1.0f - a) * i;

    /* P = F P F' + Q, F = diag(1, a) */
    f->p11 += Q_SOC_PER_S * dt;
    f->p12 *= a;
    f->p22 = a * a * f->p22 + Q_V1_PER_S * dt;

    /* ---- update ---------------------------------------------------------- */
    const float h1 = ocv_slope(f->soc);
    const float h2 = -1.0f;
    const float v_pred = ocv_from_soc(f->soc) - f->v1 - r0 * i;
    const float y = cell_voltage_v - v_pred;

    /* Measurement noise grows with current: the 1-RC model is less accurate
     * under load, so trust voltage most when the cell is resting. */
    const float model_err = 0.3f * r0 * i;
    const float r = R_MEAS_V2 + model_err * model_err;

    /* S = H P H' + R */
    const float ph1 = f->p11 * h1 + f->p12 * h2;
    const float ph2 = f->p12 * h1 + f->p22 * h2;
    const float s = h1 * ph1 + h2 * ph2 + r;
    const float k1 = ph1 / s;
    const float k2 = ph2 / s;

    f->soc += k1 * y;
    f->v1 += k2 * y;

    /* P = (I - K H) P, then re-symmetrise */
    const float n11 = f->p11 - k1 * ph1;
    const float n12 = f->p12 - k1 * ph2;
    const float n22 = f->p22 - k2 * ph2;
    f->p11 = (n11 > P_FLOOR) ? n11 : P_FLOOR;
    f->p22 = (n22 > P_FLOOR) ? n22 : P_FLOOR;
    f->p12 = n12;

    f->soc = clampf(f->soc, -0.05f, 1.05f);
    f->innov = y;
}
