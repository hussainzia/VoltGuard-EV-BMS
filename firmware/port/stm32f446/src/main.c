/**
 * @file main.c
 * @brief STM32F446 application: 100 ms BMS task around the portable core.
 *
 *   t = 0 ms   ADCV (cell conversion) ......................... AFE
 *   t = 3 ms   read cells (4 register groups x 8 devices, PEC-checked)
 *   every 10th cycle: ADAX + read NTCs
 *   ADC: current, pack and DC-link voltage
 *   CAN: newest VCU command (0x100)
 *   bms_step() -> contactors, balancing (WRCFGA), 5 CAN frames
 *   kick the independent watchdog
 *
 * A missed deadline or a hang starves the IWDG (200 ms) and the external
 * hardware monitor; both leave the contactors open (drivers have pull-downs).
 */
#include <string.h>
#include "bms.h"
#include "board.h"
#include "ltc6811.h"
#include "periph.h"
#include "stm32f4xx.h"

#define TASK_PERIOD_MS 100U

static bms_t g_bms;
static bms_inputs_t g_in;
static bms_outputs_t g_out;

static void wait_ms(uint32_t ms)
{
    const uint32_t t0 = millis();
    while ((millis() - t0) < ms) {
    }
}

int main(void)
{
    systick_init();
    gpio_init();
    contactors_write(0U);
    adc_init();
    can_init();
    ltc6811_init();
    iwdg_init();
    bms_init(&g_bms);
    (void)memset(&g_in, 0, sizeof(g_in));

    uint32_t next = millis();
    uint32_t cycle = 0U;
    int temps_ok = 1;
    for (;;) {
        while ((int32_t)(millis() - next) < 0) {
        }
        next += TASK_PERIOD_MS;

        /* ---- cell voltages / temperatures ------------------------------------ */
        ltc6811_wakeup();
        ltc6811_start_cells();
        wait_ms(3U);
        const int cells_ok = ltc6811_read_cells(g_in.cell_v);
        if ((cycle % 10U) == 0U) {
            ltc6811_start_aux();
            wait_ms(3U);
            temps_ok = ltc6811_read_temps(g_in.temp_c);
        }
        g_in.afe_ok = (uint8_t)((cells_ok != 0) && (temps_ok != 0));

        /* ---- current and HV sense ----------------------------------------------- */
        const float vi = adc_read_volts(0U) * CURRENT_DIVIDER;
        g_in.pack_current_a = (vi - CURRENT_ZERO_V) / CURRENT_V_PER_A;
        g_in.pack_voltage_v = adc_read_volts(8U) / HV_V_PER_V;
        g_in.link_voltage_v = adc_read_volts(9U) / HV_V_PER_V;

        /* ---- discrete inputs and VCU command ---------------------------------------- */
        g_in.contactor_fb = contactors_feedback();
        g_in.charger_connected = charger_present();
        g_in.hw_monitor_alarm = hw_monitor_alarm();
        g_in.vcu_frame_valid = (uint8_t)can_receive_latest(0x100U, g_in.vcu_frame);
        g_in.dt_s = (float)TASK_PERIOD_MS / 1000.0f;

        /* ---- BMS core ------------------------------------------------------------------ */
        bms_step(&g_bms, &g_in, &g_out);

        /* ---- actuate ----------------------------------------------------------------- */
        contactors_write(g_out.contactor_cmd);
        ltc6811_set_balancing(g_out.balance_mask);
        for (uint32_t i = 0U; i < g_out.n_can_tx; i++) {
            (void)can_send(&g_out.can_tx[i]);
        }
        iwdg_kick();
        cycle++;
    }
}
