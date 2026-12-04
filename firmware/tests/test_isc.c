/* Internal-short detector driven with synthetic per-cell SOC trajectories. */
#include <string.h>
#include "test.h"
#include "isc_detect.h"
#include "ocv.h"

static float frand(unsigned *s)
{
    *s = *s * 1103515245u + 12345u;
    return (float)((*s >> 16) & 0x7FFF) / 32767.0f - 0.5f;
}

/* Run `hours` of a daily profile: discharge 40 % over 2 h, park, charge back
 * at night. Cells have +-3 % capacity spread; `leak_cell` leaks `leak_a`. */
static isc_detect_t run_profile(float hours, int leak_cell, float leak_a, float noise_soc)
{
    static isc_detect_t d;
    isc_detect_init(&d);
    float soc[BMS_NUM_CELLS], cap[BMS_NUM_CELLS], v[BMS_NUM_CELLS], t[BMS_NUM_TEMPS];
    unsigned seed = 7;
    for (unsigned i = 0; i < BMS_NUM_CELLS; i++) {
        cap[i] = BMS_CELL_CAPACITY_AH * (1.0f + 0.06f * frand(&seed));
        soc[i] = 0.9f + 0.02f * frand(&seed);
    }
    for (unsigned k = 0; k < BMS_NUM_TEMPS; k++) {
        t[k] = 25.0f;
    }
    const float dt = 60.0f;
    for (float th = 0.0f; th < hours; th += dt / 3600.0f) {
        const float hod = fmodf(th, 24.0f);
        float i_pack = 0.0f;
        if (hod >= 8.0f && hod < 10.0f) {
            i_pack = 20.0f;
        } else if (hod >= 22.0f && hod < 24.0f) {
            i_pack = -20.0f;
        }
        float est[BMS_NUM_CELLS];
        for (unsigned i = 0; i < BMS_NUM_CELLS; i++) {
            float ic = i_pack + (((int)i == leak_cell) ? leak_a : 0.0f) + 0.002f;
            soc[i] -= ic * dt / (3600.0f * cap[i]);
            est[i] = soc[i] + noise_soc * frand(&seed);
            v[i] = ocv_from_soc(soc[i]) - 0.001f * i_pack;
        }
        static const float zero[BMS_NUM_CELLS];
        isc_detect_step(&d, est, zero, v, t, i_pack, dt);
    }
    return d;
}

static void test_healthy_pack_no_alarm(void)
{
    isc_detect_t d = run_profile(72.0f, -1, 0.0f, 0.002f);
    CHECK(d.risk == 0);
    CHECK(d.suspect == -1);
    for (unsigned i = 0; i < BMS_NUM_CELLS; i++) {
        CHECK(fabsf(d.cell[i].leak_a) < ISC_ADVISORY_A);
    }
}

static void test_soft_short_found_and_located(void)
{
    /* 0.05 A leak ~ a 75 ohm short: invisible to voltage thresholds */
    isc_detect_t d = run_profile(48.0f, 37, 0.05f, 0.002f);
    CHECK(d.risk >= 1);
    CHECK(d.suspect == 37);
    CHECK_NEAR(d.cell[37].leak_a, 0.05, 0.01);
}

static void test_hard_short_escalates(void)
{
    isc_detect_t d = run_profile(12.0f, 5, 0.8f, 0.002f);
    CHECK(d.risk == 3);
    CHECK(d.suspect == 5);
    CHECK_NEAR(d.cell[5].leak_a, 0.8, 0.1);
}

static void test_capacity_mismatch_is_not_a_leak(void)
{
    /* A 10 % smaller cell drifts with every Ah but not with time. */
    static isc_detect_t d;
    isc_detect_init(&d);
    float soc[BMS_NUM_CELLS], v[BMS_NUM_CELLS], t[BMS_NUM_TEMPS];
    for (unsigned i = 0; i < BMS_NUM_CELLS; i++) {
        soc[i] = 0.9f;
    }
    for (unsigned k = 0; k < BMS_NUM_TEMPS; k++) {
        t[k] = 25.0f;
    }
    for (float th = 0.0f; th < 72.0f; th += 1.0f / 60.0f) {
        const float hod = fmodf(th, 24.0f);
        const float i_pack = (hod >= 8.0f && hod < 12.0f) ? 15.0f : ((hod >= 20.0f) ? -15.0f : 0.0f);
        for (unsigned i = 0; i < BMS_NUM_CELLS; i++) {
            const float cap = (i == 3) ? 90.0f : 100.0f;
            soc[i] -= i_pack * 60.0f / (3600.0f * cap);
            v[i] = ocv_from_soc(soc[i]);
        }
        static const float zero[BMS_NUM_CELLS];
        isc_detect_step(&d, soc, zero, v, t, i_pack, 60.0f);
    }
    CHECK(d.cell[3].level == 0);
    CHECK(fabsf(d.cell[3].leak_a) < ISC_ADVISORY_A);
}

static void test_reset_clears_latch(void)
{
    isc_detect_t d = run_profile(12.0f, 5, 0.8f, 0.002f);
    CHECK(d.risk == 3);
    isc_detect_reset(&d);
    CHECK(d.risk == 0 && d.suspect == -1);
}

int main(void)
{
    RUN(test_healthy_pack_no_alarm);
    RUN(test_soft_short_found_and_located);
    RUN(test_hard_short_escalates);
    RUN(test_capacity_mismatch_is_not_a_leak);
    RUN(test_reset_clears_latch);
    TEST_MAIN_END();
}
