/**
 * @file soc_ekf.h
 * @brief Per-cell state-of-charge estimation with an extended Kalman filter.
 *
 * Model (1-RC equivalent circuit, current positive on discharge):
 *
 *   soc[k+1] = soc[k] - i*dt / (3600*Q)
 *   v1[k+1]  = a*v1[k] + R1*(1-a)*i,          a = exp(-dt/tau1)
 *   v[k]     = OCV(soc[k]) - v1[k] - R0(T)*i
 *
 * State x = [soc, v1], scalar measurement v. The cell current includes the
 * cell's own balancing bleed current, so balancing does not look like a leak.
 */
#ifndef SOC_EKF_H
#define SOC_EKF_H

typedef struct {
    float soc;
    float v1;
    float p11, p12, p22;   /* symmetric 2x2 covariance */
    float innov;           /* last innovation (V)      */
} soc_ekf_t;

void  soc_ekf_init(soc_ekf_t *f, float rested_voltage);
void  soc_ekf_step(soc_ekf_t *f, float cell_current_a, float cell_voltage_v,
                   float temp_c, float dt_s);
float soc_ekf_r0(float temp_c);

#endif /* SOC_EKF_H */
