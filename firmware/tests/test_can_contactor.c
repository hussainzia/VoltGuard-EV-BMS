#include <string.h>
#include "test.h"
#include "can_msgs.h"
#include "contactor.h"
#include "pec15.h"

static void test_crc8_sae_j1850_check_value(void)
{
    const uint8_t msg[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc8_sae_j1850(msg, 9) == 0x4B);   /* catalogued check value */
}

static void test_pec15_datasheet_values(void)
{
    const uint8_t wrcfga[] = {0x00, 0x01};
    const uint8_t rdcva[] = {0x00, 0x04};
    CHECK(pec15(wrcfga, 2) == 0x3D6E);   /* LTC681x datasheet examples */
    CHECK(pec15(rdcva, 2) == 0x07C2);
}

static void test_bit_packing_roundtrip(void)
{
    uint8_t d[8];
    memset(d, 0, 8);
    can_put_bits(d, 3, 13, 0x1ABC);
    can_put_bits(d, 20, 4, 0x9);
    CHECK(can_get_bits(d, 3, 13) == 0x1ABC);
    CHECK(can_get_bits(d, 20, 4) == 0x9);
    can_put_bits(d, 3, 13, 0);
    CHECK(can_get_bits(d, 20, 4) == 0x9);
}

static void test_e2e_detects_corruption_and_sequence(void)
{
    vcu_command_t c = {VCU_REQ_DRIVE, 0, 0, 5, 0};
    uint8_t f[8];
    vcu_command_pack(&c, f);
    CHECK(e2e_check(CAN_ID_VCU_COMMAND, f, 5, 4, 0) == E2E_OK);
    CHECK(e2e_check(CAN_ID_VCU_COMMAND, f, 5, 5, 0) == E2E_REPEATED);
    CHECK(e2e_check(CAN_ID_VCU_COMMAND, f, 5, 1, 0) == E2E_WRONG_SEQUENCE);
    f[0] ^= 0x04;   /* flip one payload bit */
    CHECK(e2e_check(CAN_ID_VCU_COMMAND, f, 5, 4, 0) == E2E_CRC_ERROR);
    /* the same payload under a different CAN ID must not validate */
    vcu_command_pack(&c, f);
    CHECK(e2e_crc(0x101, f) != f[7]);
}

static void test_vcu_unpack(void)
{
    vcu_command_t c = {VCU_REQ_CHARGE, 1, 0, 9, 0}, r;
    uint8_t f[8];
    vcu_command_pack(&c, f);
    vcu_command_unpack(f, &r);
    CHECK(r.request == VCU_REQ_CHARGE && r.fault_reset == 1 && r.isc_reset == 0 && r.alive == 9);
}

/* ---- contactor sequencing with a simple DC-link RC model ---------------------- */
typedef struct { float link; float cap_tau; int weld; int no_cap; } hv_t;

static void hv_step(hv_t *h, const contactor_t *c, bms_inputs_t *in, float dt)
{
    const float vpack = 355.0f;
    in->dt_s = dt;
    in->pack_voltage_v = vpack;
    in->pack_current_a = 0.0f;
    if ((c->cmd & CONT_NEG) && (c->cmd & CONT_POS)) {
        h->link = vpack;
    } else if ((c->cmd & CONT_NEG) && (c->cmd & CONT_PRE)) {
        if (h->no_cap) {
            h->link = vpack;
        } else if (h->cap_tau > 0.0f) {
            h->link += (vpack - h->link) * (1.0f - expf(-dt / h->cap_tau));
        }
    } else {
        h->link *= 0.99f;
    }
    in->link_voltage_v = h->link;
    in->contactor_fb = c->cmd | (h->weld ? CONT_POS : 0);
}

static void test_precharge_sequence(void)
{
    contactor_t c;
    contactor_init(&c);
    bms_inputs_t in;
    memset(&in, 0, sizeof(in));
    hv_t h = {0, 0.05f, 0, 0};
    float t = 0;
    while (c.state != CONT_CLOSED && t < 5) {
        hv_step(&h, &c, &in, 0.01f);
        contactor_step(&c, 1, &in);
        t += 0.01f;
    }
    CHECK(c.state == CONT_CLOSED);
    CHECK(c.cmd == (CONT_NEG | CONT_POS));       /* precharge relay released */
    CHECK(t > 0.1f && t < 0.5f);                  /* ~3 tau of 50 ms */
    for (int k = 0; k < 20; k++) {
        hv_step(&h, &c, &in, 0.01f);
        contactor_step(&c, 0, &in);
    }
    CHECK(c.state == CONT_OPEN && c.cmd == 0);
}

static void test_precharge_timeout_on_bus_short(void)
{
    contactor_t c;
    contactor_init(&c);
    bms_inputs_t in;
    memset(&in, 0, sizeof(in));
    hv_t h = {0, 0.0f, 0, 0};                    /* link never charges */
    for (int k = 0; k < 500; k++) {
        hv_step(&h, &c, &in, 0.01f);
        contactor_step(&c, 1, &in);
    }
    CHECK(c.state == CONT_ERROR);
    CHECK(c.fault & FAULT_PRECHARGE);
}

static void test_precharge_too_fast_rejected(void)
{
    contactor_t c;
    contactor_init(&c);
    bms_inputs_t in;
    memset(&in, 0, sizeof(in));
    hv_t h = {0, 0.05f, 0, 1};                   /* missing DC-link capacitance */
    for (int k = 0; k < 100; k++) {
        hv_step(&h, &c, &in, 0.005f);
        contactor_step(&c, 1, &in);
    }
    CHECK(c.state == CONT_ERROR);
}

static void test_weld_detection(void)
{
    contactor_t c;
    contactor_init(&c);
    bms_inputs_t in;
    memset(&in, 0, sizeof(in));
    hv_t h = {0, 0.05f, 1, 0};                    /* POS feedback stuck closed */
    for (int k = 0; k < 20; k++) {
        hv_step(&h, &c, &in, 0.01f);
        contactor_step(&c, 0, &in);
    }
    CHECK(c.fault & FAULT_CONTACTOR_WELD);
}

int main(void)
{
    RUN(test_crc8_sae_j1850_check_value);
    RUN(test_pec15_datasheet_values);
    RUN(test_bit_packing_roundtrip);
    RUN(test_e2e_detects_corruption_and_sequence);
    RUN(test_vcu_unpack);
    RUN(test_precharge_sequence);
    RUN(test_precharge_timeout_on_bus_short);
    RUN(test_precharge_too_fast_rejected);
    RUN(test_weld_detection);
    TEST_MAIN_END();
}
