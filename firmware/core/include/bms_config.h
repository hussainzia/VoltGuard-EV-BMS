/**
 * @file bms_config.h
 * @brief Compile-time configuration of the VoltGuard BMS.
 *
 * Reference pack: 96S1P, 100 Ah NMC prismatic cells (~355 V nominal, ~35 kWh),
 * 8 modules x 12 cells, 2 NTC thermistors per module.
 * All values are SI units unless the name says otherwise.
 */
#ifndef BMS_CONFIG_H
#define BMS_CONFIG_H

/* ---------------------------------------------------------------- topology */
#define BMS_NUM_CELLS            96U
#define BMS_CELLS_PER_MODULE     12U
#define BMS_NUM_MODULES          (BMS_NUM_CELLS / BMS_CELLS_PER_MODULE)
#define BMS_NUM_TEMPS            16U        /* 2 per module, each covers 6 cells */
#define BMS_CELLS_PER_TEMP       (BMS_NUM_CELLS / BMS_NUM_TEMPS)

/* -------------------------------------------------------------- cell model */
#define BMS_CELL_CAPACITY_AH     100.0f
#define BMS_CELL_R0_OHM          0.0010f    /* ohmic resistance at 25 degC   */
#define BMS_CELL_R1_OHM          0.0012f    /* 1-RC polarisation resistance  */
#define BMS_CELL_TAU1_S          60.0f      /* 1-RC time constant            */
#define BMS_BALANCE_RES_OHM      33.0f      /* passive bleed resistor        */

/* -------------------------------------------------- protection thresholds */
#define BMS_CELL_OV_WARN_V       4.18f
#define BMS_CELL_OV_FAULT_V      4.25f
#define BMS_CELL_UV_WARN_V       3.10f
#define BMS_CELL_UV_FAULT_V      2.80f
#define BMS_CELL_V_PLAUS_MIN_V   0.50f      /* below: open wire / sensor fault */
#define BMS_CELL_V_PLAUS_MAX_V   5.00f
#define BMS_TEMP_OT_DIS_WARN_C   50.0f
#define BMS_TEMP_OT_DIS_FAULT_C  60.0f
#define BMS_TEMP_OT_CHG_FAULT_C  45.0f
#define BMS_TEMP_UT_CHG_FAULT_C  0.0f       /* no charging below 0 degC (Li plating) */
#define BMS_TEMP_UT_DIS_FAULT_C  (-20.0f)
#define BMS_TEMP_PLAUS_MIN_C     (-45.0f)
#define BMS_TEMP_PLAUS_MAX_C     125.0f
#define BMS_IMBALANCE_WARN_V     0.100f     /* conventional imbalance alarm   */
#define BMS_OC_MARGIN            1.20f      /* trip at 120 % of the limit ... */
#define BMS_OC_ABS_DIS_A         600.0f     /* ... or above absolute values   */
#define BMS_OC_ABS_CHG_A         300.0f
#define BMS_PACK_V_PLAUS_TOL     0.03f      /* sum(cells) vs pack sensor     */

#define BMS_DEBOUNCE_V_S         0.5f
#define BMS_DEBOUNCE_T_S         2.0f
#define BMS_DEBOUNCE_I_S         1.0f
#define BMS_DEBOUNCE_PLAUS_S     1.0f

/* ----------------------------------------------------------- power limits */
#define BMS_MAX_DIS_CURRENT_A    400.0f
#define BMS_MAX_CHG_CURRENT_A    200.0f
#define BMS_LIMIT_SLEW_A_PER_S   200.0f

/* ----------------------------------------------------- contactor sequence */
#define BMS_PRECHARGE_DONE_RATIO 0.95f
#define BMS_PRECHARGE_TIMEOUT_S  3.0f
#define BMS_PRECHARGE_MIN_S      0.02f      /* faster than this: no capacitor / short */
#define BMS_CONTACTOR_SETTLE_S   0.05f
#define BMS_CONTACTOR_OPEN_I_A   5.0f       /* open only below this current ... */
#define BMS_CONTACTOR_OPEN_MAX_S 1.0f       /* ... or after this delay          */

/* ---------------------------------------------------------------- balancing */
#define BMS_BAL_START_SOC        0.006f     /* start above min + 0.6 % SOC */
#define BMS_BAL_STOP_SOC         0.002f
#define BMS_BAL_MAX_PER_MODULE   4U
#define BMS_BAL_MAX_TEMP_C       50.0f

/* ----------------------------------------------------- communication / E2E */
#define BMS_VCU_TIMEOUT_S        0.5f
#define BMS_E2E_MAX_DELTA        2U         /* tolerated alive-counter jump */

/* ---------------------------------------- internal short circuit detection */
#define ISC_SAMPLE_PERIOD_S      60.0f      /* detector update rate           */
#define ISC_FORGET_HOURS         24.0f      /* RLS memory                      */
/* History needed before the leak estimator may claim a level: the estimate is
 * noisy for the first hours (Kalman transients after charge/drive), and a
 * smaller claimed leak needs a longer baseline to resolve. */
#define ISC_HISTORY_CRITICAL_H   3.0f
#define ISC_HISTORY_WARNING_H    6.0f
#define ISC_HISTORY_ADVISORY_H   24.0f
#define ISC_ADVISORY_A           0.015f     /* 15 mA leak: ~10x healthy self-discharge */
#define ISC_WARNING_A            0.100f
#define ISC_CRITICAL_A           0.500f
#define ISC_MIN_Z                6.0f       /* estimate / standard error       */
#define ISC_CONFIRM_SAMPLES      10U        /* consecutive samples to confirm  */
#define ISC_REST_BASE_N          10U        /* samples averaged for the rest baseline */
#define ISC_DEV_BASELINE_TAU_H   12.0f      /* thermal offset learning time constant */
#define ISC_THERMAL_DT_C         3.0f       /* sensor above module mate by ... */

/* --------------------------------------------------------------- scheduling */
#define BMS_MAX_DTC              16U

#endif /* BMS_CONFIG_H */
