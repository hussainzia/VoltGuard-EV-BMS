/**
 * @file contactor.h
 * @brief High-voltage contactor and precharge sequencing.
 *
 *  OPEN --close--> CLOSING_NEG --fb ok--> PRECHARGING --V_link >= 95 % V_pack--> CLOSING_POS --fb ok--> CLOSED
 *  CLOSED --open--> OPENING (wait for |I| < 5 A or 1 s) --> OPEN
 *  any error (precharge timeout / too fast, feedback mismatch, weld) --> ERROR
 */
#ifndef CONTACTOR_H
#define CONTACTOR_H

#include <stdint.h>
#include "bms_types.h"

#define CONT_NEG 0x01U
#define CONT_POS 0x02U
#define CONT_PRE 0x04U

typedef struct {
    contactor_state_t state;
    uint8_t cmd;
    float   timer;
    float   link_start_v;  /* DC-link voltage when precharge began */
    uint32_t fault;    /* FAULT_PRECHARGE / FAULT_CONTACTOR_WELD */
} contactor_t;

void contactor_init(contactor_t *c);
void contactor_step(contactor_t *c, uint8_t want_closed, const bms_inputs_t *in);

#endif /* CONTACTOR_H */
