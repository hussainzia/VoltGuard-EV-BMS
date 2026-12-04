#include "test.h"
#include "ocv.h"
#include "soc_ekf.h"
#include "bms_config.h"

static void test_ocv_table_monotonic_and_inverse(void)
{
    float prev = 0.0f;
    for (int i = 0; i <= 100; i++) {
        const float soc = (float)i / 100.0f;
        const float v = ocv_from_soc(soc);
        CHECK(v > prev || i == 0);
        prev = v;
        CHECK_NEAR(soc_from_ocv(v), soc, 1e-4);
        CHECK(ocv_slope(soc) > 0.0f);
    }
    CHECK_NEAR(ocv_from_soc(-1.0f), 3.0, 1e-6);
    CHECK_NEAR(ocv_from_soc(2.0f), 4.2, 1e-6);
}

/* Simulate a cell with the filter's own model and a wrong initial guess. */
static void test_ekf_converges_from_wrong_initial_soc(void)
{
    soc_ekf_t f;
    float soc_true = 0.80f;
    float v1 = 0.0f;
    soc_ekf_init(&f, ocv_from_soc(0.50f));        /* 30 % wrong */
    const float dt = 1.0f;
    const float a = expf(-dt / BMS_CELL_TAU1_S);
    unsigned seed = 1;
    for (int k = 0; k < 3600; k++) {
        const float i = (k % 600 < 300) ? 50.0f : -20.0f;   /* pulsed load */
        soc_true -= i * dt / (3600.0f * BMS_CELL_CAPACITY_AH);
        v1 = a * v1 + BMS_CELL_R1_OHM * (1.0f - a) * i;
        seed = seed * 1103515245u + 12345u;
        const float noise = ((float)((seed >> 16) & 0x7FFF) / 32767.0f - 0.5f) * 0.002f;
        const float v = ocv_from_soc(soc_true) - v1 - soc_ekf_r0(25.0f) * i + noise;
        soc_ekf_step(&f, i, v, 25.0f, dt);
    }
    CHECK_NEAR(f.soc, soc_true, 0.01);
}

static void test_ekf_coulomb_counts_at_rest_voltage_consistent(void)
{
    soc_ekf_t f;
    soc_ekf_init(&f, ocv_from_soc(0.60f));
    for (int k = 0; k < 600; k++) {
        soc_ekf_step(&f, 0.0f, ocv_from_soc(0.60f), 25.0f, 1.0f);
    }
    CHECK_NEAR(f.soc, 0.60, 0.002);
    CHECK(f.p11 > 0.0f && f.p22 > 0.0f);
}

int main(void)
{
    RUN(test_ocv_table_monotonic_and_inverse);
    RUN(test_ekf_converges_from_wrong_initial_soc);
    RUN(test_ekf_coulomb_counts_at_rest_voltage_consistent);
    TEST_MAIN_END();
}
