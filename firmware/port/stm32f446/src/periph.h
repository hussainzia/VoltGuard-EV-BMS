/**
 * @file periph.h
 * @brief On-chip peripherals used by the BMS: bxCAN, ADC, GPIO, IWDG, SysTick.
 */
#ifndef PERIPH_H
#define PERIPH_H

#include <stdint.h>
#include "bms_types.h"

void     systick_init(void);
uint32_t millis(void);

void     gpio_init(void);
void     contactors_write(uint8_t cmd);       /* bit0 NEG, bit1 POS, bit2 PRE */
uint8_t  contactors_feedback(void);
uint8_t  charger_present(void);
uint8_t  hw_monitor_alarm(void);

void     adc_init(void);
float    adc_read_volts(uint32_t channel);    /* 16-sample average */

void     can_init(void);
int      can_send(const can_frame_t *f);
/** Fetch the newest pending frame with the given ID; returns 1 if found. */
int      can_receive_latest(uint32_t id, uint8_t data[8]);

void     iwdg_init(void);
void     iwdg_kick(void);

#endif /* PERIPH_H */
