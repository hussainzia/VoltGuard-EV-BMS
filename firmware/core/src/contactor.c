/**
 * @file contactor.c
 * @brief Contactor state machine (see contactor.h).
 */
#include <math.h>
#include "contactor.h"

static void go(contactor_t *c, contactor_state_t s, uint8_t cmd)
{
    c->state = s;
    c->cmd = cmd;
    c->timer = 0.0f;
}

void contactor_init(contactor_t *c)
{
    c->state = CONT_OPEN;
    c->cmd = 0U;
    c->timer = 0.0f;
    c->fault = 0U;
}

void contactor_step(contactor_t *c, uint8_t want_closed, const bms_inputs_t *in)
{
    const uint8_t fb = in->contactor_fb;
    c->timer += in->dt_s;

    switch (c->state) {
    case CONT_OPEN:
        if ((fb & (CONT_POS | CONT_NEG)) != 0U) {
            if (c->timer > BMS_CONTACTOR_SETTLE_S) {
                c->fault |= FAULT_CONTACTOR_WELD;   /* commanded open but reads closed */
                go(c, CONT_ERROR, 0U);
            }
        } else if (want_closed != 0U) {
            go(c, CONT_CLOSING_NEG, CONT_NEG);
        } else {
            c->timer = 0.0f;
        }
        break;

    case CONT_CLOSING_NEG:
        if (want_closed == 0U) {
            go(c, CONT_OPEN, 0U);
        } else if ((fb & CONT_NEG) != 0U) {
            go(c, CONT_PRECHARGING, CONT_NEG | CONT_PRE);
            c->link_start_v = in->link_voltage_v;
        } else if (c->timer > (4.0f * BMS_CONTACTOR_SETTLE_S)) {
            c->fault |= FAULT_PRECHARGE;
            go(c, CONT_ERROR, 0U);
        } else {
            /* waiting for feedback */
        }
        break;

    case CONT_PRECHARGING: {
        const float target = BMS_PRECHARGE_DONE_RATIO * in->pack_voltage_v;
        if (want_closed == 0U) {
            go(c, CONT_OPEN, 0U);
        } else if (in->link_voltage_v >= target) {
            const uint8_t was_discharged = (c->link_start_v < (0.5f * in->pack_voltage_v)) ? 1U : 0U;
            if ((was_discharged != 0U) && (c->timer < BMS_PRECHARGE_MIN_S)) {
                /* Charged impossibly fast from a discharged link: no DC-link
                 * capacitance or a sensor fault. A link that still holds charge
                 * (quick re-close) legitimately reaches the target at once. */
                c->fault |= FAULT_PRECHARGE;
                go(c, CONT_ERROR, 0U);
            } else {
                go(c, CONT_CLOSING_POS, CONT_NEG | CONT_PRE | CONT_POS);
            }
        } else if (c->timer > BMS_PRECHARGE_TIMEOUT_S) {
            /* Link never charged: short on the HV bus or a failed precharge path. */
            c->fault |= FAULT_PRECHARGE;
            go(c, CONT_ERROR, 0U);
        } else {
            /* charging the DC link through the precharge resistor */
        }
        break;
    }

    case CONT_CLOSING_POS:
        if (want_closed == 0U) {
            go(c, CONT_OPENING, CONT_NEG);
        } else if ((fb & CONT_POS) != 0U) {
            go(c, CONT_CLOSED, CONT_NEG | CONT_POS);   /* drop the precharge relay */
        } else if (c->timer > (4.0f * BMS_CONTACTOR_SETTLE_S)) {
            c->fault |= FAULT_PRECHARGE;
            go(c, CONT_ERROR, 0U);
        } else {
            /* waiting for feedback */
        }
        break;

    case CONT_CLOSED:
        if (want_closed == 0U) {
            go(c, CONT_OPENING, CONT_NEG | CONT_POS);
        }
        break;

    case CONT_OPENING:
        /* Avoid breaking large DC currents (arcing): wait for the inverter to
         * ramp down, but never longer than BMS_CONTACTOR_OPEN_MAX_S. */
        if ((fabsf(in->pack_current_a) < BMS_CONTACTOR_OPEN_I_A) || (c->timer > BMS_CONTACTOR_OPEN_MAX_S)) {
            go(c, CONT_OPEN, 0U);
        }
        break;

    case CONT_ERROR:
    default:
        c->cmd = 0U;   /* stay open until the BMS is reset */
        break;
    }
}
