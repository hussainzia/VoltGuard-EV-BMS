/**
 * @file bms.c
 * @brief Top-level BMS state machine and data flow.
 *
 * Per step:
 *   1. VCU command: E2E check, timeout supervision
 *   2. cell statistics, per-cell EKF SOC (cell current = pack + own bleed)
 *   3. internal-short detector on balancing-corrected SOC
 *   4. power limits, protection, fault latching and DTCs
 *   5. state machine and contactor sequencing
 *   6. balancing decision
 *   7. outputs and periodic CAN frames
 */
#include <math.h>
#include <string.h>
#include "bms.h"
#include "can_msgs.h"

#define TX_PERIOD_S 0.1f

uint32_t bms_context_size(void) { return (uint32_t)sizeof(bms_t); }
uint32_t bms_abi_version(void) { return BMS_ABI_VERSION; }
uint32_t bms_inputs_size(void) { return (uint32_t)sizeof(bms_inputs_t); }
uint32_t bms_outputs_size(void) { return (uint32_t)sizeof(bms_outputs_t); }

uint32_t bms_dtc_count(const bms_t *b) { return b->diag.n; }

uint32_t bms_dtc_code(const bms_t *b, uint32_t index)
{
    return (index < b->diag.n) ? b->diag.dtc[index].code : 0U;
}

void bms_init(bms_t *b)
{
    (void)memset(b, 0, sizeof(*b));
    b->state = BMS_STATE_INIT;
    protection_init(&b->prot);
    power_limits_init(&b->limits);
    balancing_init(&b->bal);
    contactor_init(&b->cont);
    isc_detect_init(&b->isc);
    diag_init(&b->diag);
}

static void handle_vcu(bms_t *b, const bms_inputs_t *in, uint8_t *fault_reset, uint8_t *isc_reset)
{
    *fault_reset = 0U;
    *isc_reset = 0U;
    b->vcu_age_s += in->dt_s;
    if (in->vcu_frame_valid == 0U) {
        return;
    }
    vcu_command_t cmd;
    vcu_command_unpack(in->vcu_frame, &cmd);
    const e2e_status_t st = e2e_check(CAN_ID_VCU_COMMAND, in->vcu_frame, cmd.alive, b->vcu_last_alive,
                                      (b->vcu_seen == 0U) ? 1U : 0U);
    if (st == E2E_OK) {
        b->vcu_seen = 1U;
        b->vcu_last_alive = cmd.alive;
        b->vcu_age_s = 0.0f;
        b->e2e_errors = 0U;
        b->vcu_req = (cmd.request <= (uint8_t)VCU_REQ_CHARGE) ? (vcu_request_t)cmd.request : VCU_REQ_NONE;
        *fault_reset = cmd.fault_reset;
        *isc_reset = cmd.isc_reset;
    } else {
        if (b->e2e_errors < 255U) {
            b->e2e_errors++;
        }
        if (st == E2E_CRC_ERROR) {
            /* do not adopt the alive counter of a corrupted frame */
        } else {
            b->vcu_last_alive = cmd.alive;
        }
    }
}

void bms_step(bms_t *b, const bms_inputs_t *in, bms_outputs_t *out)
{
    const float dt = in->dt_s;
    b->uptime_s += dt;
    (void)memset(out, 0, sizeof(*out));

    uint8_t fault_reset = 0U;
    uint8_t isc_reset = 0U;
    handle_vcu(b, in, &fault_reset, &isc_reset);

    cell_stats_t st;
    cell_stats(in, &st);

    /* ---- initialisation from rested voltages -------------------------------- */
    if (b->initialised == 0U) {
        for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
            soc_ekf_init(&b->ekf[i], in->cell_v[i]);
        }
        b->initialised = 1U;
        b->state = BMS_STATE_STANDBY;
    }

    /* ---- SOC estimation -------------------------------------------------------- */
    float soc_min = 2.0f;
    float soc_max = -1.0f;
    const uint8_t sensors_ok = (st.v_min > BMS_CELL_V_PLAUS_MIN_V) && (st.v_max < BMS_CELL_V_PLAUS_MAX_V);
    for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
        const float i_bal = balancing_current(&b->bal, i, in->cell_v[i]);
        const float t_cell = in->temp_c[i / BMS_CELLS_PER_TEMP];
        if (sensors_ok != 0U) {
            soc_ekf_step(&b->ekf[i], in->pack_current_a + i_bal, in->cell_v[i], t_cell, dt);
        }
        b->bal_ah[i] += i_bal * dt / 3600.0f;
        b->soc_unbal[i] = b->ekf[i].soc + b->bal_ah[i] / BMS_CELL_CAPACITY_AH;
        out->soc_cell[i] = b->ekf[i].soc;
        soc_min = fminf(soc_min, b->ekf[i].soc);
        soc_max = fmaxf(soc_max, b->ekf[i].soc);
    }
    /* Keep the bleed bookkeeping small: subtracting a common offset from every
     * cell does not change the relative SOC the detector uses. */
    {
        float m = b->bal_ah[0];
        for (uint32_t i = 1U; i < BMS_NUM_CELLS; i++) {
            m = fminf(m, b->bal_ah[i]);
        }
        if (m > 1.0f) {
            for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
                b->bal_ah[i] -= m;
            }
        }
    }
    /* User SOC: reaches 0 % when the weakest cell is empty and 100 % when the
     * strongest is full, and moves smoothly in between. */
    const float spread = soc_max - soc_min;
    float soc_pack = (spread < 0.999f) ? (soc_min / (1.0f - spread)) : soc_min;
    soc_pack = fminf(fmaxf(soc_pack, 0.0f), 1.0f);

    /* ---- internal short circuit detection ---------------------------------------- */
    if (sensors_ok != 0U) {
        float bal_soc[BMS_NUM_CELLS];
        for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
            bal_soc[i] = b->bal_ah[i] / BMS_CELL_CAPACITY_AH;
        }
        isc_detect_step(&b->isc, b->soc_unbal, bal_soc, in->cell_v, in->temp_c, in->pack_current_a, dt);
    }
    if (isc_reset != 0U) {
        isc_detect_reset(&b->isc);
        b->faults &= ~FAULT_ISC_CRITICAL;
    }

    /* ---- power limits -------------------------------------------------------------- */
    /* Over-current is judged against the limits published last step: that is
     * what the inverter / charger was told and could react to. */
    const float pub_dis = b->limits.i_dis;
    const float pub_chg = b->limits.i_chg;
    const uint8_t active = (b->state == BMS_STATE_DRIVE) || (b->state == BMS_STATE_CHARGE);
    const float charge_cap = (b->isc.risk >= (uint8_t)ISC_RISK_WARNING) ? 0.80f : 1.01f;
    power_limits_step(&b->limits, st.v_min, st.v_max, soc_min, soc_max, st.t_min, st.t_max,
                      charge_cap, (active && (b->faults == 0U)) ? 1U : 0U, dt);

    /* ---- protection ------------------------------------------------------------------ */
    uint32_t warn = 0U;
    uint32_t new_faults = protection_step(&b->prot, in, &st,
                                          (pub_dis > 1.0f) ? pub_dis : BMS_MAX_DIS_CURRENT_A,
                                          (pub_chg > 1.0f) ? pub_chg : BMS_MAX_CHG_CURRENT_A,
                                          (b->state == BMS_STATE_CHARGE) ? 1U : 0U, &warn);
    if (in->afe_ok == 0U) {
        b->afe_bad_s += dt;
    } else {
        b->afe_bad_s = 0.0f;
    }
    if (b->afe_bad_s > 1.0f) {
        new_faults |= FAULT_AFE_COMM;
    }
    if (in->hw_monitor_alarm != 0U) {
        new_faults |= FAULT_HW_MONITOR;
    }
    const uint8_t closing = (b->state == BMS_STATE_PRECHARGE) || (active != 0U);
    if ((closing != 0U) && (b->vcu_age_s > BMS_VCU_TIMEOUT_S)) {
        new_faults |= FAULT_VCU_TIMEOUT;
    }
    if ((closing != 0U) && (b->e2e_errors >= 3U)) {
        new_faults |= FAULT_VCU_E2E;
    }
    if (b->isc.risk >= (uint8_t)ISC_RISK_CRITICAL) {
        new_faults |= FAULT_ISC_CRITICAL;
    }
    if (b->isc.risk >= (uint8_t)ISC_RISK_WARNING) {
        warn |= WARN_ISC_WARNING;
    } else if (b->isc.risk >= (uint8_t)ISC_RISK_ADVISORY) {
        warn |= WARN_ISC_ADVISORY;
    } else {
        /* no finding */
    }
    if (soc_pack < 0.05f) {
        warn |= WARN_LOW_SOC;
    }
    new_faults |= b->cont.fault;
    b->cont.fault = 0U;

    /* DTCs for faults that are new this step */
    const uint32_t rising = new_faults & ~b->faults;
    for (uint32_t bit = 0U; bit < 32U; bit++) {
        if (((rising >> bit) & 1U) != 0U) {
            diag_report(&b->diag, (uint16_t)(0x0A00U + bit), b->uptime_s, soc_pack,
                        st.v_min, st.v_max, st.t_max, in->pack_current_a,
                        (int16_t)((((uint32_t)1U << bit) & (FAULT_CELL_UV | FAULT_CELL_OV)) ? st.v_min_idx : -1));
        }
    }
    if (b->isc.risk > b->last_isc_risk) {
        diag_report(&b->diag, (uint16_t)(0x0B00U + b->isc.risk), b->uptime_s, soc_pack, st.v_min, st.v_max,
                    st.t_max, in->pack_current_a, b->isc.suspect);
    }
    b->last_isc_risk = b->isc.risk;
    b->faults |= new_faults;
    b->warnings = warn;

    /* Fault reset from the VCU: only clears conditions that are gone. An ISC
     * critical finding needs the service reset (isc_reset). */
    if ((fault_reset != 0U) && (new_faults == 0U)) {
        b->faults &= FAULT_ISC_CRITICAL;
        if (b->cont.state == CONT_ERROR) {
            contactor_init(&b->cont);
        }
    }

    /* ---- state machine ------------------------------------------------------------- */
    uint8_t want_closed = 0U;
    switch (b->state) {
    case BMS_STATE_STANDBY:
        if (b->faults != 0U) {
            b->state = BMS_STATE_FAULT;
        } else if (b->vcu_req == VCU_REQ_DRIVE) {
            b->charge_mode = 0U;
            b->state = BMS_STATE_PRECHARGE;
        } else if ((b->vcu_req == VCU_REQ_CHARGE) && (in->charger_connected != 0U)) {
            b->charge_mode = 1U;
            b->state = BMS_STATE_PRECHARGE;
        } else {
            /* stay */
        }
        break;
    case BMS_STATE_PRECHARGE:
        want_closed = 1U;
        if (b->faults != 0U) {
            b->state = BMS_STATE_FAULT;
        } else if (b->vcu_req == VCU_REQ_NONE) {
            b->state = BMS_STATE_STANDBY;
        } else if (b->cont.state == CONT_CLOSED) {
            b->state = (b->charge_mode != 0U) ? BMS_STATE_CHARGE : BMS_STATE_DRIVE;
        } else {
            /* sequencing */
        }
        break;
    case BMS_STATE_DRIVE:
        want_closed = 1U;
        if (b->faults != 0U) {
            b->state = BMS_STATE_FAULT;
        } else if (b->vcu_req != VCU_REQ_DRIVE) {
            b->state = BMS_STATE_STANDBY;
        } else {
            /* driving */
        }
        break;
    case BMS_STATE_CHARGE:
        want_closed = 1U;
        if (b->faults != 0U) {
            b->state = BMS_STATE_FAULT;
        } else if ((b->vcu_req != VCU_REQ_CHARGE) || (in->charger_connected == 0U)) {
            b->state = BMS_STATE_STANDBY;
        } else {
            /* charging */
        }
        break;
    case BMS_STATE_FAULT:
        if (b->faults == 0U) {
            b->state = BMS_STATE_STANDBY;
        }
        break;
    case BMS_STATE_INIT:
    default:
        b->state = BMS_STATE_STANDBY;
        break;
    }
    if (b->state == BMS_STATE_STANDBY) {
        want_closed = 0U;
    }
    contactor_step(&b->cont, want_closed, in);
    if ((b->cont.fault != 0U) && (b->state != BMS_STATE_FAULT)) {
        b->faults |= b->cont.fault;
        b->cont.fault = 0U;
        b->state = BMS_STATE_FAULT;
    }

    /* ---- balancing: at rest or while charging, never with faults or a suspect cell */
    const uint8_t quiet = (fabsf(in->pack_current_a) < 2.0f) || (b->state == BMS_STATE_CHARGE);
    const uint8_t bal_ok = (quiet != 0U) && (b->faults == 0U) && (b->isc.risk < (uint8_t)ISC_RISK_WARNING) &&
                           ((b->state == BMS_STATE_STANDBY) || (b->state == BMS_STATE_CHARGE));
    balancing_step(&b->bal, out->soc_cell, in->temp_c, bal_ok);

    /* ---- outputs ----------------------------------------------------------------------- */
    out->state = (uint8_t)b->state;
    out->contactor_state = (uint8_t)b->cont.state;
    out->contactor_cmd = b->cont.cmd;
    out->faults = b->faults;
    out->warnings = b->warnings;
    (void)memcpy(out->balance_mask, b->bal.mask, sizeof(out->balance_mask));
    out->soc_pack = soc_pack;
    out->soc_min = soc_min;
    out->soc_max = soc_max;
    out->i_dis_limit_a = b->limits.i_dis;
    out->i_chg_limit_a = b->limits.i_chg;
    out->p_dis_limit_w = b->limits.i_dis * in->pack_voltage_v;
    out->p_chg_limit_w = b->limits.i_chg * in->pack_voltage_v;
    out->v_cell_min = st.v_min;
    out->v_cell_max = st.v_max;
    out->v_min_idx = st.v_min_idx;
    out->v_max_idx = st.v_max_idx;
    out->t_min_c = st.t_min;
    out->t_max_c = st.t_max;
    out->isc_risk = b->isc.risk;
    out->isc_cell = b->isc.suspect;
    out->isc_detector = b->isc.detectors;
    out->isc_rest_z_max = b->isc.rest_z_max;
    for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
        out->isc_leak_cell[i] = b->isc.cell[i].leak_a;
    }
    if (b->isc.suspect >= 0) {
        const isc_cell_t *c = &b->isc.cell[b->isc.suspect];
        out->isc_leak_a = c->leak_a;
        out->isc_leak_z = c->leak_z;
        out->isc_r_ohm = (c->leak_a > 1.0e-4f) ? (in->cell_v[b->isc.suspect] / c->leak_a) : 0.0f;
    }
    out->n_dtc = b->diag.n;

    /* ---- CAN transmit schedule ---------------------------------------------------- */
    b->tx_timer_s += dt;
    if (b->tx_timer_s >= TX_PERIOD_S) {
        b->tx_timer_s = 0.0f;
        b->tx_alive = (uint8_t)((b->tx_alive + 1U) & 0x0FU);
        bms_status_pack(out, in->pack_voltage_v, in->pack_current_a, b->tx_alive, &out->can_tx[0]);
        bms_limits_pack(out, b->tx_alive, &out->can_tx[1]);
        bms_cellstats_pack(out, &out->can_tx[2]);
        bms_faults_pack(out, b->tx_alive, &out->can_tx[3]);
        bms_isc_pack(out, b->tx_alive, &out->can_tx[4]);
        out->n_can_tx = 5U;
    }
}
