/**
 * @file bms_types.h
 * @brief Inputs, outputs and enumerations of the VoltGuard BMS core.
 *
 * The core is a pure function of (inputs, time step): the same code runs on the
 * STM32 target and in the PC software-in-the-loop (SIL) simulation. Structures
 * use fixed-size arrays and no pointers so they can be mirrored from Python.
 */
#ifndef BMS_TYPES_H
#define BMS_TYPES_H

#include <stdint.h>
#include "bms_config.h"

#define BMS_CAN_TX_MAX  6U
#define BMS_BAL_WORDS   ((BMS_NUM_CELLS + 31U) / 32U)

typedef enum {
    BMS_STATE_INIT = 0,
    BMS_STATE_STANDBY = 1,
    BMS_STATE_PRECHARGE = 2,
    BMS_STATE_DRIVE = 3,
    BMS_STATE_CHARGE = 4,
    BMS_STATE_FAULT = 5
} bms_state_t;

typedef enum {
    CONT_OPEN = 0,
    CONT_CLOSING_NEG = 1,
    CONT_PRECHARGING = 2,
    CONT_CLOSING_POS = 3,
    CONT_CLOSED = 4,
    CONT_OPENING = 5,
    CONT_ERROR = 6
} contactor_state_t;

typedef enum {
    VCU_REQ_NONE = 0,
    VCU_REQ_DRIVE = 1,
    VCU_REQ_CHARGE = 2
} vcu_request_t;

/** Fault bits (latched; open contactors). */
#define FAULT_CELL_OV ((uint32_t)1U << 0)
#define FAULT_CELL_UV ((uint32_t)1U << 1)
#define FAULT_OT_DISCHARGE ((uint32_t)1U << 2)
#define FAULT_OT_CHARGE ((uint32_t)1U << 3)
#define FAULT_UT_CHARGE ((uint32_t)1U << 4)
#define FAULT_UT_DISCHARGE ((uint32_t)1U << 5)
#define FAULT_OC_DISCHARGE ((uint32_t)1U << 6)
#define FAULT_OC_CHARGE ((uint32_t)1U << 7)
#define FAULT_CELL_SENSOR ((uint32_t)1U << 8)
#define FAULT_TEMP_SENSOR ((uint32_t)1U << 9)
#define FAULT_PACK_V_PLAUS ((uint32_t)1U << 10)
#define FAULT_PRECHARGE ((uint32_t)1U << 11)
#define FAULT_CONTACTOR_WELD ((uint32_t)1U << 12)
#define FAULT_VCU_TIMEOUT ((uint32_t)1U << 13)
#define FAULT_VCU_E2E ((uint32_t)1U << 14)
#define FAULT_AFE_COMM ((uint32_t)1U << 15)
#define FAULT_ISC_CRITICAL ((uint32_t)1U << 16)
#define FAULT_HW_MONITOR ((uint32_t)1U << 17)

/** Warning bits (not latched; derate power). */
#define WARN_CELL_OV ((uint32_t)1U << 0)
#define WARN_CELL_UV ((uint32_t)1U << 1)
#define WARN_OT ((uint32_t)1U << 2)
#define WARN_IMBALANCE ((uint32_t)1U << 3)
#define WARN_ISC_ADVISORY ((uint32_t)1U << 4)
#define WARN_ISC_WARNING ((uint32_t)1U << 5)
#define WARN_LOW_SOC ((uint32_t)1U << 6)

typedef enum {
    ISC_RISK_NONE = 0,
    ISC_RISK_ADVISORY = 1,  /* elevated self-discharge: schedule service       */
    ISC_RISK_WARNING = 2,   /* developing short: limit SOC, service promptly    */
    ISC_RISK_CRITICAL = 3   /* hard short / thermal event: open contactors      */
} isc_risk_t;

typedef struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  data[8];
} can_frame_t;

typedef struct {
    float    dt_s;                        /* time since previous step          */
    float    cell_v[BMS_NUM_CELLS];       /* V, from the AFE                   */
    float    temp_c[BMS_NUM_TEMPS];       /* degC                              */
    float    pack_current_a;              /* + discharge, - charge             */
    float    pack_voltage_v;              /* battery side of the contactors    */
    float    link_voltage_v;              /* inverter / DC-link side           */
    uint8_t  afe_ok;                      /* AFE frames passed their PEC check */
    uint8_t  charger_connected;
    uint8_t  contactor_fb;                /* bit0 NEG, bit1 POS, bit2 PRE      */
    uint8_t  hw_monitor_alarm;            /* independent RTL monitor tripped   */
    uint8_t  vcu_frame_valid;             /* a VCU command frame arrived       */
    uint8_t  vcu_frame[8];
} bms_inputs_t;

typedef struct {
    uint8_t  state;                       /* bms_state_t                         */
    uint8_t  contactor_state;             /* contactor_state_t                   */
    uint8_t  contactor_cmd;               /* bit0 NEG, bit1 POS, bit2 PRE        */
    uint8_t  isc_risk;                    /* isc_risk_t                          */
    uint32_t faults;
    uint32_t warnings;
    uint32_t balance_mask[BMS_BAL_WORDS];
    float    soc_pack;                    /* 0..1, user-facing                   */
    float    soc_cell[BMS_NUM_CELLS];     /* per-cell EKF estimates              */
    float    soc_min;
    float    soc_max;
    float    i_dis_limit_a;
    float    i_chg_limit_a;
    float    p_dis_limit_w;
    float    p_chg_limit_w;
    float    v_cell_min;
    float    v_cell_max;
    uint16_t v_min_idx;
    uint16_t v_max_idx;
    float    t_max_c;
    float    t_min_c;
    /* internal short circuit detector */
    int16_t  isc_cell;                    /* suspect cell index or -1            */
    float    isc_leak_a;                  /* estimated leakage current           */
    float    isc_leak_z;                  /* estimate / standard error           */
    float    isc_r_ohm;                   /* estimated short resistance          */
    float    isc_leak_cell[BMS_NUM_CELLS];/* per-cell leakage estimates (A)      */
    float    isc_rest_z_max;
    uint8_t  isc_detector;                /* bit0 leak RLS, bit1 rest test, bit2 thermal */
    uint8_t  n_dtc;
    uint8_t  n_can_tx;
    can_frame_t can_tx[BMS_CAN_TX_MAX];
} bms_outputs_t;

#endif /* BMS_TYPES_H */
