/**
 * @file bms.h
 * @brief VoltGuard BMS top level.
 *
 * Usage (target or SIL):
 *
 *     static bms_t bms;                 // or a caller-provided buffer of bms_context_size()
 *     bms_init(&bms);
 *     every 10..1000 ms:  bms_step(&bms, &inputs, &outputs);
 *
 * No dynamic memory, no recursion, no floating-point doubles.
 */
#ifndef BMS_H
#define BMS_H

#include <stdint.h>
#include "bms_types.h"
#include "soc_ekf.h"
#include "protection.h"
#include "power_limits.h"
#include "balancing.h"
#include "contactor.h"
#include "isc_detect.h"
#include "diag.h"

#define BMS_ABI_VERSION 3U

typedef struct {
    bms_state_t   state;
    uint8_t       initialised;
    uint8_t       charge_mode;
    float         uptime_s;
    soc_ekf_t     ekf[BMS_NUM_CELLS];
    float         bal_ah[BMS_NUM_CELLS];     /* charge bled per cell (Ah)      */
    float         soc_unbal[BMS_NUM_CELLS];  /* SOC with bleeding added back  */
    protection_t  prot;
    power_limits_t limits;
    balancing_t   bal;
    contactor_t   cont;
    isc_detect_t  isc;
    diag_t        diag;
    uint32_t      faults;                    /* latched                        */
    uint32_t      warnings;
    vcu_request_t vcu_req;
    float         vcu_age_s;
    uint8_t       vcu_seen;
    uint8_t       vcu_last_alive;
    uint8_t       e2e_errors;
    float         afe_bad_s;
    float         tx_timer_s;
    uint8_t       tx_alive;
    uint8_t       last_isc_risk;
} bms_t;

uint32_t bms_context_size(void);
uint32_t bms_abi_version(void);
uint32_t bms_inputs_size(void);
uint32_t bms_outputs_size(void);

void bms_init(bms_t *b);
void bms_step(bms_t *b, const bms_inputs_t *in, bms_outputs_t *out);

/** Number of stored DTCs and access by index (for service tools / SIL). */
uint32_t bms_dtc_count(const bms_t *b);
uint32_t bms_dtc_code(const bms_t *b, uint32_t index);

#endif /* BMS_H */
