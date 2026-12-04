/**
 * @file ltc6811.c
 * @brief LTC6811-1 daisy-chain driver.
 *
 * Written from the LTC6811 datasheet command set (ADCV 0x0360 in 7 kHz mode,
 * RDCVA..D 0x0004/0x0006/0x0008/0x000A, ADAX 0x0560, RDAUXA 0x000C,
 * WRCFGA 0x0001). Every command and every 6-byte register group carries a
 * PEC15. Reads return the device closest to the MCU first; writes must send
 * the data for the last device in the chain first.
 *
 * Status: compiles for the target; not yet validated against silicon.
 */
#include <math.h>
#include <string.h>
#include "ltc6811.h"
#include "board.h"
#include "pec15.h"
#include "stm32f4xx.h"

static void cs(int assert_cs)
{
    if (assert_cs != 0) {   /* active low */
        GPIOA->BSRR = GPIO_BSRR_BR15;
    } else {
        GPIOA->BSRR = GPIO_BSRR_BS15;
    }
}

static uint8_t spi_xfer(uint8_t out)
{
    while ((SPI1->SR & SPI_SR_TXE) == 0U) {
    }
    *(volatile uint8_t *)&SPI1->DR = out;
    while ((SPI1->SR & SPI_SR_RXNE) == 0U) {
    }
    return *(volatile uint8_t *)&SPI1->DR;
}

static void delay_us(uint32_t us)
{
    /* coarse busy-wait; only used for isoSPI wake-up timing */
    volatile uint32_t n = us * (BOARD_SYSCLK_HZ / 4000000U);
    while (n-- > 0U) {
    }
}

static void send_cmd(uint16_t cmd)
{
    uint8_t c[4];
    c[0] = (uint8_t)(cmd >> 8);
    c[1] = (uint8_t)cmd;
    const uint16_t p = pec15(c, 2U);
    c[2] = (uint8_t)(p >> 8);
    c[3] = (uint8_t)p;
    for (uint32_t i = 0U; i < 4U; i++) {
        (void)spi_xfer(c[i]);
    }
}

void ltc6811_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    /* PA5/6/7 AF5 (SPI1), PA15 output (CS) */
    GPIOA->MODER &= ~(GPIO_MODER_MODER5 | GPIO_MODER_MODER6 | GPIO_MODER_MODER7 | GPIO_MODER_MODER15);
    GPIOA->MODER |= GPIO_MODER_MODER5_1 | GPIO_MODER_MODER6_1 | GPIO_MODER_MODER7_1 | GPIO_MODER_MODER15_0;
    GPIOA->AFR[0] |= (5U << GPIO_AFRL_AFSEL5_Pos) | (5U << GPIO_AFRL_AFSEL6_Pos) | (5U << GPIO_AFRL_AFSEL7_Pos);
    GPIOA->OSPEEDR |= GPIO_OSPEEDR_OSPEED5 | GPIO_OSPEEDR_OSPEED7;
    cs(0);
    /* Mode 3 (CPOL=1, CPHA=1), master, 84 MHz / 128 = 656 kHz (< 1 MHz isoSPI) */
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_CPOL | SPI_CR1_CPHA | (6U << SPI_CR1_BR_Pos) | SPI_CR1_SSM | SPI_CR1_SSI;
    SPI1->CR1 |= SPI_CR1_SPE;
}

void ltc6811_wakeup(void)
{
    /* Each device needs a CS pulse to wake its isoSPI port; one per device. */
    for (uint32_t i = 0U; i < AFE_NUM_DEVICES; i++) {
        cs(1);
        delay_us(10U);
        cs(0);
        delay_us(300U);
    }
}

void ltc6811_start_cells(void)
{
    cs(1);
    send_cmd(0x0360U);
    cs(0);
}

void ltc6811_start_aux(void)
{
    cs(1);
    send_cmd(0x0560U);
    cs(0);
}

/* Read one 6-byte register group from all devices; returns 1 if all PECs match. */
static int read_group(uint16_t cmd, uint8_t data[AFE_NUM_DEVICES][6])
{
    int ok = 1;
    cs(1);
    send_cmd(cmd);
    for (uint32_t d = 0U; d < AFE_NUM_DEVICES; d++) {
        uint8_t rx[8];
        for (uint32_t i = 0U; i < 8U; i++) {
            rx[i] = spi_xfer(0xFFU);
        }
        const uint16_t pec = (uint16_t)(((uint16_t)rx[6] << 8U) | rx[7]);
        if (pec15(rx, 6U) != pec) {
            ok = 0;
        }
        (void)memcpy(data[d], rx, 6U);
    }
    cs(0);
    return ok;
}

int ltc6811_read_cells(float cell_v[BMS_NUM_CELLS])
{
    static const uint16_t groups[4] = {0x0004U, 0x0006U, 0x0008U, 0x000AU};
    uint8_t buf[AFE_NUM_DEVICES][6];
    int ok = 1;
    for (uint32_t g = 0U; g < 4U; g++) {
        ok &= read_group(groups[g], buf);
        for (uint32_t d = 0U; d < AFE_NUM_DEVICES; d++) {
            for (uint32_t c = 0U; c < 3U; c++) {
                const uint16_t code = (uint16_t)(buf[d][2U * c] | ((uint16_t)buf[d][2U * c + 1U] << 8U));
                cell_v[d * AFE_CELLS_PER_DEVICE + g * 3U + c] = (float)code * 100.0e-6f;
            }
        }
    }
    return ok;
}

static float ntc_to_c(float v)
{
    if ((v <= 0.01f) || (v >= (AFE_VREF2 - 0.01f))) {
        return -99.0f;      /* open / shorted sensor: protection flags it as implausible */
    }
    const float r = NTC_PULLUP * v / (AFE_VREF2 - v);
    const float inv_t = (1.0f / 298.15f) + logf(r / NTC_R25) / NTC_BETA;
    return (1.0f / inv_t) - 273.15f;
}

int ltc6811_read_temps(float temp_c[BMS_NUM_TEMPS])
{
    uint8_t buf[AFE_NUM_DEVICES][6];
    const int ok = read_group(0x000CU, buf);   /* RDAUXA: GPIO1, GPIO2, GPIO3 */
    for (uint32_t d = 0U; d < AFE_NUM_DEVICES; d++) {
        for (uint32_t k = 0U; k < 2U; k++) {
            const uint16_t code = (uint16_t)(buf[d][2U * k] | ((uint16_t)buf[d][2U * k + 1U] << 8U));
            temp_c[2U * d + k] = ntc_to_c((float)code * 100.0e-6f);
        }
    }
    return ok;
}

void ltc6811_set_balancing(const uint32_t *mask)
{
    cs(1);
    send_cmd(0x0001U);   /* WRCFGA */
    /* Data for the LAST device in the chain is shifted out first. */
    for (int32_t d = (int32_t)AFE_NUM_DEVICES - 1; d >= 0; d--) {
        uint16_t dcc = 0U;
        for (uint32_t c = 0U; c < AFE_CELLS_PER_DEVICE; c++) {
            const uint32_t cell = (uint32_t)d * AFE_CELLS_PER_DEVICE + c;
            if (((mask[cell / 32U] >> (cell % 32U)) & 1U) != 0U) {
                dcc |= (uint16_t)(1U << c);
            }
        }
        uint8_t cfg[6];
        cfg[0] = 0xFCU;                              /* GPIO pull-downs off, REFON */
        cfg[1] = 0x00U;                              /* VUV/VOV unused (BMS checks in firmware) */
        cfg[2] = 0x00U;
        cfg[3] = 0x00U;
        cfg[4] = (uint8_t)(dcc & 0xFFU);             /* DCC1..8  */
        /* DCTO = 2: balancing switches turn off by themselves about a minute after
         * the last refresh, so a hung MCU cannot leave bleed resistors on. */
        cfg[5] = (uint8_t)(0x20U | ((dcc >> 8U) & 0x0FU));   /* DCTO, DCC9..12 */
        const uint16_t p = pec15(cfg, 6U);
        for (uint32_t i = 0U; i < 6U; i++) {
            (void)spi_xfer(cfg[i]);
        }
        (void)spi_xfer((uint8_t)(p >> 8));
        (void)spi_xfer((uint8_t)p);
    }
    cs(0);
}
