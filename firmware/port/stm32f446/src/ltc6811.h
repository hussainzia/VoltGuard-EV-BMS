/**
 * @file ltc6811.h
 * @brief Daisy-chained LTC6811-1 battery monitors over isoSPI (via LTC6820).
 */
#ifndef LTC6811_H
#define LTC6811_H

#include <stdint.h>
#include "bms_config.h"

void ltc6811_init(void);
void ltc6811_wakeup(void);
/** Start cell conversion (ADCV, 7 kHz mode, all cells, discharge not permitted). */
void ltc6811_start_cells(void);
/** Start GPIO conversion (ADAX, all GPIOs) for the NTCs. */
void ltc6811_start_aux(void);
/** Read all cell voltages; returns 1 if every frame passed its PEC check. */
int  ltc6811_read_cells(float cell_v[BMS_NUM_CELLS]);
/** Read GPIO1/GPIO2 NTC voltages and convert to degC; returns 1 on PEC success. */
int  ltc6811_read_temps(float temp_c[BMS_NUM_TEMPS]);
/** Write balancing switches (DCC bits) to every device. */
void ltc6811_set_balancing(const uint32_t *mask);

#endif /* LTC6811_H */
