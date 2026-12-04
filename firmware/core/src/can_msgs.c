/**
 * @file can_msgs.c
 * @brief CAN signal packing (Intel byte order) and E2E protection.
 */
#include <string.h>
#include "can_msgs.h"

uint8_t crc8_sae_j1850(const uint8_t *data, uint32_t len)
{
    uint8_t crc = 0xFFU;
    for (uint32_t i = 0U; i < len; i++) {
        crc = (uint8_t)(crc ^ data[i]);
        for (uint32_t b = 0U; b < 8U; b++) {
            const uint8_t shifted = (uint8_t)(crc << 1U);
            crc = ((crc & 0x80U) != 0U) ? (uint8_t)(shifted ^ 0x1DU) : shifted;
        }
    }
    return (uint8_t)(crc ^ 0xFFU);
}

uint8_t e2e_crc(uint32_t can_id, const uint8_t *payload7)
{
    uint8_t buf[9];
    buf[0] = (uint8_t)(can_id & 0xFFU);
    buf[1] = (uint8_t)((can_id >> 8U) & 0xFFU);
    (void)memcpy(&buf[2], payload7, 7U);
    return crc8_sae_j1850(buf, 9U);
}

void can_put_bits(uint8_t *data, uint32_t start, uint32_t len, uint32_t value)
{
    for (uint32_t i = 0U; i < len; i++) {
        const uint32_t bit = start + i;
        const uint8_t mask = (uint8_t)(1U << (bit % 8U));
        if (((value >> i) & 1U) != 0U) {
            data[bit / 8U] |= mask;
        } else {
            data[bit / 8U] &= (uint8_t)~mask;
        }
    }
}

uint32_t can_get_bits(const uint8_t *data, uint32_t start, uint32_t len)
{
    uint32_t v = 0U;
    for (uint32_t i = 0U; i < len; i++) {
        const uint32_t bit = start + i;
        if (((data[bit / 8U] >> (bit % 8U)) & 1U) != 0U) {
            v |= ((uint32_t)1U << i);
        }
    }
    return v;
}

void e2e_protect(uint32_t can_id, uint8_t *data, uint8_t alive, uint32_t alive_start_bit)
{
    can_put_bits(data, alive_start_bit, 4U, (uint32_t)(alive & 0x0FU));
    data[7] = e2e_crc(can_id, data);
}

e2e_status_t e2e_check(uint32_t can_id, const uint8_t *data, uint8_t alive, uint8_t last_alive,
                       uint8_t first)
{
    if (e2e_crc(can_id, data) != data[7]) {
        return E2E_CRC_ERROR;
    }
    if (first != 0U) {
        return E2E_OK;
    }
    const uint8_t delta = (uint8_t)((alive - last_alive) & 0x0FU);
    if (delta == 0U) {
        return E2E_REPEATED;
    }
    if (delta > BMS_E2E_MAX_DELTA) {
        return E2E_WRONG_SEQUENCE;
    }
    return E2E_OK;
}

static uint32_t to_raw(float value, float factor, float offset, uint32_t len)
{
    const float max = (float)(((uint32_t)1U << len) - 1U);
    float raw = (value - offset) / factor + 0.5f;
    raw = (raw < 0.0f) ? 0.0f : ((raw > max) ? max : raw);
    return (uint32_t)raw;
}

static uint32_t to_raw_signed(float value, float factor, uint32_t len)
{
    const float lim = (float)((uint32_t)1U << (len - 1U));
    float raw = value / factor;
    raw = (raw >= 0.0f) ? (raw + 0.5f) : (raw - 0.5f);
    raw = (raw < -lim) ? -lim : ((raw > (lim - 1.0f)) ? (lim - 1.0f) : raw);
    const int32_t s = (int32_t)raw;
    return (uint32_t)s & (((uint32_t)1U << len) - 1U);
}

void vcu_command_unpack(const uint8_t *data, vcu_command_t *cmd)
{
    cmd->request = (uint8_t)can_get_bits(data, 0U, 2U);
    cmd->fault_reset = (uint8_t)can_get_bits(data, 2U, 1U);
    cmd->isc_reset = (uint8_t)can_get_bits(data, 3U, 1U);
    cmd->alive = (uint8_t)can_get_bits(data, 48U, 4U);
    cmd->crc = data[7];
}

void vcu_command_pack(const vcu_command_t *cmd, uint8_t *data)
{
    (void)memset(data, 0, 8U);
    can_put_bits(data, 0U, 2U, cmd->request);
    can_put_bits(data, 2U, 1U, cmd->fault_reset);
    can_put_bits(data, 3U, 1U, cmd->isc_reset);
    e2e_protect(CAN_ID_VCU_COMMAND, data, cmd->alive, 48U);
}

static void frame_init(can_frame_t *f, uint32_t id)
{
    f->id = id;
    f->dlc = 8U;
    (void)memset(f->data, 0, 8U);
}

void bms_status_pack(const bms_outputs_t *o, float pack_v, float pack_i, uint8_t alive, can_frame_t *f)
{
    frame_init(f, CAN_ID_BMS_STATUS);
    can_put_bits(f->data, 0U, 4U, o->state);
    can_put_bits(f->data, 4U, 4U, o->contactor_state);
    can_put_bits(f->data, 8U, 16U, to_raw(pack_v, 0.1f, 0.0f, 16U));
    can_put_bits(f->data, 24U, 16U, to_raw_signed(pack_i, 0.1f, 16U));
    can_put_bits(f->data, 40U, 8U, to_raw(o->soc_pack * 100.0f, 0.5f, 0.0f, 8U));
    can_put_bits(f->data, 48U, 2U, o->isc_risk);
    e2e_protect(f->id, f->data, alive, 52U);
}

void bms_limits_pack(const bms_outputs_t *o, uint8_t alive, can_frame_t *f)
{
    frame_init(f, CAN_ID_BMS_LIMITS);
    can_put_bits(f->data, 0U, 14U, to_raw(o->i_dis_limit_a, 0.1f, 0.0f, 14U));
    can_put_bits(f->data, 14U, 14U, to_raw(o->i_chg_limit_a, 0.1f, 0.0f, 14U));
    can_put_bits(f->data, 28U, 12U, to_raw(o->p_dis_limit_w / 1000.0f, 0.1f, 0.0f, 12U));
    can_put_bits(f->data, 40U, 12U, to_raw(o->p_chg_limit_w / 1000.0f, 0.1f, 0.0f, 12U));
    e2e_protect(f->id, f->data, alive, 52U);
}

void bms_cellstats_pack(const bms_outputs_t *o, can_frame_t *f)
{
    frame_init(f, CAN_ID_BMS_CELLSTATS);
    can_put_bits(f->data, 0U, 16U, to_raw(o->v_cell_max, 0.001f, 0.0f, 16U));
    can_put_bits(f->data, 16U, 16U, to_raw(o->v_cell_min, 0.001f, 0.0f, 16U));
    can_put_bits(f->data, 32U, 8U, o->v_max_idx);
    can_put_bits(f->data, 40U, 8U, o->v_min_idx);
    can_put_bits(f->data, 48U, 8U, to_raw(o->t_max_c, 1.0f, -40.0f, 8U));
    can_put_bits(f->data, 56U, 8U, to_raw(o->t_min_c, 1.0f, -40.0f, 8U));
}

void bms_faults_pack(const bms_outputs_t *o, uint8_t alive, can_frame_t *f)
{
    frame_init(f, CAN_ID_BMS_FAULTS);
    can_put_bits(f->data, 0U, 24U, o->faults & 0xFFFFFFU);
    can_put_bits(f->data, 24U, 16U, o->warnings & 0xFFFFU);
    can_put_bits(f->data, 40U, 8U, o->n_dtc);
    e2e_protect(f->id, f->data, alive, 48U);
}

void bms_isc_pack(const bms_outputs_t *o, uint8_t alive, can_frame_t *f)
{
    frame_init(f, CAN_ID_BMS_ISC);
    can_put_bits(f->data, 0U, 8U, (o->isc_cell < 0) ? 255U : (uint32_t)o->isc_cell);
    can_put_bits(f->data, 8U, 2U, o->isc_risk);
    can_put_bits(f->data, 10U, 3U, o->isc_detector);
    can_put_bits(f->data, 16U, 16U, to_raw(o->isc_leak_a, 0.001f, 0.0f, 16U));
    can_put_bits(f->data, 32U, 16U, to_raw(o->isc_r_ohm, 0.1f, 0.0f, 16U));
    e2e_protect(f->id, f->data, alive, 48U);
}
