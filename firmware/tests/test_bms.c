/* Integration tests of the full BMS step function. */
#include <string.h>
#include "test.h"
#include "bms.h"
#include "can_msgs.h"
#include "ocv.h"

static bms_t g_bms;
static bms_inputs_t in;
static bms_outputs_t out;
static uint8_t alive;
static float link_v;

static void rested(float soc)
{
    memset(&in, 0, sizeof(in));
    for (unsigned i = 0; i < BMS_NUM_CELLS; i++) {
        in.cell_v[i] = ocv_from_soc(soc);
    }
    for (unsigned k = 0; k < BMS_NUM_TEMPS; k++) {
        in.temp_c[k] = 25.0f;
    }
    in.pack_voltage_v = ocv_from_soc(soc) * (float)BMS_NUM_CELLS;
    in.afe_ok = 1;
    link_v = 0;
}

static void step(float dt, uint8_t request, uint8_t reset)
{
    vcu_command_t c = {request, reset, 0, alive, 0};
    alive = (uint8_t)((alive + 1) & 0x0F);
    vcu_command_pack(&c, in.vcu_frame);
    in.vcu_frame_valid = 1;
    in.dt_s = dt;
    /* ideal contactors + DC link */
    in.contactor_fb = out.contactor_cmd;
    if ((out.contactor_cmd & CONT_NEG) && (out.contactor_cmd & (CONT_POS | CONT_PRE))) {
        link_v += (in.pack_voltage_v - link_v) * 0.3f;
    } else {
        link_v *= 0.9f;
    }
    in.link_voltage_v = link_v;
    bms_step(&g_bms, &in, &out);
}

static void test_abi(void)
{
    CHECK(bms_inputs_size() == sizeof(bms_inputs_t));
    CHECK(bms_outputs_size() == sizeof(bms_outputs_t));
    CHECK(bms_context_size() == sizeof(bms_t));
}

static void test_startup_soc_and_drive(void)
{
    bms_init(&g_bms);
    rested(0.70f);
    step(0.01f, VCU_REQ_NONE, 0);
    CHECK(out.state == BMS_STATE_STANDBY);
    CHECK_NEAR(out.soc_pack, 0.70, 0.01);
    for (int k = 0; k < 200; k++) {
        step(0.01f, VCU_REQ_DRIVE, 0);
    }
    CHECK(out.state == BMS_STATE_DRIVE);
    CHECK(out.contactor_state == CONT_CLOSED);
    for (int k = 0; k < 300; k++) {
        step(0.01f, VCU_REQ_DRIVE, 0);
    }
    CHECK(out.i_dis_limit_a > 100.0f);
    CHECK(out.n_can_tx == 5 || out.n_can_tx == 0);
}

static void test_overvoltage_opens_contactors_and_logs_dtc(void)
{
    bms_init(&g_bms);
    rested(0.95f);
    for (int k = 0; k < 200; k++) {
        step(0.01f, VCU_REQ_DRIVE, 0);
    }
    CHECK(out.state == BMS_STATE_DRIVE);
    in.cell_v[42] = 4.30f;
    for (int k = 0; k < 100; k++) {
        step(0.01f, VCU_REQ_DRIVE, 0);
    }
    CHECK(out.state == BMS_STATE_FAULT);
    CHECK(out.faults & FAULT_CELL_OV);
    CHECK((out.contactor_cmd & CONT_POS) == 0);
    CHECK(bms_dtc_count(&g_bms) >= 1);
    CHECK(bms_dtc_code(&g_bms, 0) == 0x0A00);
    /* reset is refused while the condition persists, accepted once it is gone */
    step(0.01f, VCU_REQ_NONE, 1);
    CHECK(out.faults & FAULT_CELL_OV);
    in.cell_v[42] = ocv_from_soc(0.95f);
    for (int k = 0; k < 5; k++) {
        step(0.01f, VCU_REQ_NONE, 1);
    }
    CHECK(out.faults == 0);
    CHECK(out.state == BMS_STATE_STANDBY);
}

static void test_vcu_timeout_while_driving(void)
{
    bms_init(&g_bms);
    rested(0.6f);
    for (int k = 0; k < 200; k++) {
        step(0.01f, VCU_REQ_DRIVE, 0);
    }
    CHECK(out.state == BMS_STATE_DRIVE);
    in.vcu_frame_valid = 0;
    for (int k = 0; k < 80; k++) {
        in.dt_s = 0.01f;
        bms_step(&g_bms, &in, &out);
    }
    CHECK(out.faults & FAULT_VCU_TIMEOUT);
    CHECK(out.state == BMS_STATE_FAULT);
}

static void test_open_sense_wire_is_sensor_fault_not_uv(void)
{
    bms_init(&g_bms);
    rested(0.5f);
    step(0.01f, VCU_REQ_NONE, 0);
    in.cell_v[10] = 0.0f;
    for (int k = 0; k < 150; k++) {
        step(0.01f, VCU_REQ_NONE, 0);
    }
    CHECK(out.faults & FAULT_CELL_SENSOR);
    CHECK((out.faults & FAULT_CELL_UV) == 0);
}

static void test_can_frames_have_valid_e2e(void)
{
    bms_init(&g_bms);
    rested(0.5f);
    for (int k = 0; k < 20; k++) {
        step(0.05f, VCU_REQ_NONE, 0);
        if (out.n_can_tx) {
            break;
        }
    }
    CHECK(out.n_can_tx == 5);
    for (unsigned j = 0; j < out.n_can_tx; j++) {
        if (out.can_tx[j].id != CAN_ID_BMS_CELLSTATS) {
            CHECK(e2e_crc(out.can_tx[j].id, out.can_tx[j].data) == out.can_tx[j].data[7]);
        }
    }
}

int main(void)
{
    RUN(test_abi);
    RUN(test_startup_soc_and_drive);
    RUN(test_overvoltage_opens_contactors_and_logs_dtc);
    RUN(test_vcu_timeout_while_driving);
    RUN(test_open_sense_wire_is_sensor_fault_not_uv);
    RUN(test_can_frames_have_valid_e2e);
    TEST_MAIN_END();
}
