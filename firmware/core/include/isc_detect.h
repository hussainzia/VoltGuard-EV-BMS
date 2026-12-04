/**
 * @file isc_detect.h
 * @brief Early detection of internal short circuits (ISC) in individual cells.
 *
 * A developing internal short is a resistance R_isc in parallel with one cell.
 * It drains that cell with a leakage current I_leak = V_cell / R_isc long before
 * the cell over-heats. Conventional BMS thresholds (UV, OT, 100 mV imbalance)
 * only see it once the short is severe. This module looks for the leakage itself
 * with three independent detectors:
 *
 *  1. Leakage estimator (slow, sensitive). For every cell, the SOC relative to
 *     the pack mean, r_i = soc_i - mean(soc), is regressed on
 *
 *         r_i(t) = a_i + c_i * mean_soc(t) + b_i * t
 *
 *     with exponentially-weighted recursive least squares. c_i absorbs capacity
 *     mismatch (a small cell moves faster with every Ah), b_i is a drift that
 *     grows with *time* regardless of usage: a leak. I_leak = -b_i * Q.
 *     A verdict needs a large estimate, a large z-score against its own
 *     standard error (inflated for residual autocorrelation), AND a large
 *     robust z-score against the other cells' estimates.
 *
 *  2. Rest-period leak test (faster, for harder shorts). While parked no
 *     charge flows, so mismatch cannot move a cell relative to the pack. Each
 *     rest period (after 30 min relaxation) the cells' rest-voltage SOC is
 *     baselined; any later drop is scored against the other 95 cells with a
 *     robust (median / MAD) z-score and converted to an implied leak current.
 *
 *  3. Thermal corroboration. Each module has two sensors; a sensor running
 *     ISC_THERMAL_DT_C above its learned offset to its mate flags heat.
 *
 * Fused risk: ADVISORY (elevated self-discharge), WARNING (developing short),
 * CRITICAL (large leak or leak + local heating -> open contactors).
 * Findings latch until isc_detect_reset() (service action).
 */
#ifndef ISC_DETECT_H
#define ISC_DETECT_H

#include <stdint.h>
#include "bms_config.h"

typedef struct {
    /* RLS in information form: Rm * theta = zv, regressors [1, s_mean, t_h] */
    float r00, r01, r02, r11, r12, r22;
    float z0, z1, z2;
    float b;                /* drift, SOC fraction per hour   */
    float leak_a;           /* -b * Q                          */
    float leak_z;           /* leak / standard error           */
    float res_var;          /* EW residual variance            */
    float res_prev;         /* previous residual (for rho)     */
    float res_cov1;         /* EW lag-1 covariance             */
    float dev_base;         /* rest-test baseline (SOC rel. to pack)   */
    float dev_now;          /* smoothed current deviation              */
    float rest_leak_a;      /* leak implied by the current rest period */
    float rest_z;           /* rest-test robust z-score                */
    uint8_t base_ready;     /* samples in the current rest baseline   */
    uint8_t level;          /* latched risk level              */
    uint8_t pending_level;
    uint8_t pending_count;
    uint8_t rest_alarm;
} isc_cell_t;

typedef struct {
    isc_cell_t cell[BMS_NUM_CELLS];
    float t_sens_base[BMS_NUM_TEMPS];
    uint8_t thermal_flag[BMS_NUM_TEMPS];
    float  t_h;             /* hours since time origin (re-based daily) */
    float  history_h;       /* hours of data seen                       */
    float  acc_s;           /* time accumulated toward the next sample  */
    float  rest_s;          /* continuous rest time                     */
    uint8_t rest_new;       /* next rest sample starts a new baseline   */
    float  lambda;          /* RLS forgetting factor per sample         */
    uint8_t risk;
    int16_t suspect;
    uint8_t detectors;      /* bit0 leak, bit1 rest test, bit2 thermal */
    float  rest_z_max;       /* max rest-test z-score                    */
    float  rest_test_h;     /* hours into the current rest test         */
} isc_detect_t;

void isc_detect_init(isc_detect_t *d);
void isc_detect_reset(isc_detect_t *d);   /* clears latched findings */
/** Feed one BMS step; internally samples every ISC_SAMPLE_PERIOD_S. */
/**
 * @param soc      balancing-corrected SOC per cell (bleed charge added back)
 * @param bal_soc  cumulative bled charge per cell as SOC fraction (may carry a
 *                 common offset); used to correct rest voltages for balancing
 */
void isc_detect_step(isc_detect_t *d, const float *soc, const float *bal_soc, const float *cell_v,
                     const float *temp_c, float pack_current_a, float dt_s);

#endif /* ISC_DETECT_H */
