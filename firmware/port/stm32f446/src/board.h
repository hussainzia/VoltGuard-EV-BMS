/**
 * @file board.h
 * @brief Pin map and constants of the reference board (Nucleo-F446RE + BMS shield).
 *
 *  SPI1  PA5 SCK, PA6 MISO, PA7 MOSI, PA15 CS  -> LTC6820 isoSPI -> 8 x LTC6811-1
 *  CAN1  PA11 RX, PA12 TX (AF9), 500 kbit/s    -> vehicle CAN
 *  ADC1  PA0 current (Hall sensor), PB0 pack HV, PB1 DC-link HV (isolated amplifiers)
 *  GPIO  PC6 NEG, PC7 POS, PC8 PRE contactor drivers (external pull-downs = open)
 *        PC0 NEG, PC1 POS, PC2 PRE auxiliary feedback contacts (active high)
 *        PC3 charger present, PC4 hardware monitor fault_n (active low)
 */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_SYSCLK_HZ        168000000U
#define BOARD_APB1_HZ          42000000U
#define BOARD_APB2_HZ          84000000U

#define AFE_NUM_DEVICES        8U          /* LTC6811-1, 12 cells each */
#define AFE_CELLS_PER_DEVICE   12U

/* Current sensor: 2.5 V at 0 A, 4 mV/A (+-500 A), 3.3 V ADC behind a 2:3 divider */
#define CURRENT_ZERO_V         2.5f
#define CURRENT_V_PER_A        0.004f
#define CURRENT_DIVIDER        (3.0f / 2.0f)
/* HV sense: isolated amplifier, 500 V -> 2.5 V */
#define HV_V_PER_V             (2.5f / 500.0f)

/* NTC: 10 k at 25 degC, beta 3435, 10 k pull-up to VREF2 = 3.0 V */
#define NTC_R25                10000.0f
#define NTC_BETA               3435.0f
#define NTC_PULLUP             10000.0f
#define AFE_VREF2              3.0f

#endif /* BOARD_H */
