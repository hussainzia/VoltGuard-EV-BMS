/**
 * @file periph.c
 * @brief Register-level drivers (CMSIS device header only, no HAL).
 * Status: compiles for STM32F446; not yet validated on hardware.
 */
#include "periph.h"
#include "board.h"
#include "stm32f4xx.h"

/* ------------------------------------------------------------------ SysTick */
static volatile uint32_t g_ms;

void SysTick_Handler(void);
void SysTick_Handler(void)
{
    g_ms++;
}

void systick_init(void)
{
    (void)SysTick_Config(BOARD_SYSCLK_HZ / 1000U);
}

uint32_t millis(void)
{
    return g_ms;
}

/* --------------------------------------------------------------------- GPIO */
void gpio_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    /* PC6..PC8 outputs (contactor drivers), PC0..PC4 inputs with pull-downs */
    GPIOC->BSRR = GPIO_BSRR_BR6 | GPIO_BSRR_BR7 | GPIO_BSRR_BR8;
    GPIOC->MODER &= ~(GPIO_MODER_MODER6 | GPIO_MODER_MODER7 | GPIO_MODER_MODER8);
    GPIOC->MODER |= GPIO_MODER_MODER6_0 | GPIO_MODER_MODER7_0 | GPIO_MODER_MODER8_0;
    GPIOC->MODER &= ~(GPIO_MODER_MODER0 | GPIO_MODER_MODER1 | GPIO_MODER_MODER2 | GPIO_MODER_MODER3 |
                      GPIO_MODER_MODER4);
    GPIOC->PUPDR |= GPIO_PUPDR_PUPD0_1 | GPIO_PUPDR_PUPD1_1 | GPIO_PUPDR_PUPD2_1 | GPIO_PUPDR_PUPD3_1 |
                    GPIO_PUPDR_PUPD4_0;   /* fault_n pulled up: missing monitor reads as "no alarm" */
}

void contactors_write(uint8_t cmd)
{
    uint32_t set = 0U;
    uint32_t reset = 0U;
    set |= ((cmd & 0x01U) != 0U) ? GPIO_BSRR_BS6 : 0U;
    reset |= ((cmd & 0x01U) == 0U) ? GPIO_BSRR_BR6 : 0U;
    set |= ((cmd & 0x02U) != 0U) ? GPIO_BSRR_BS7 : 0U;
    reset |= ((cmd & 0x02U) == 0U) ? GPIO_BSRR_BR7 : 0U;
    set |= ((cmd & 0x04U) != 0U) ? GPIO_BSRR_BS8 : 0U;
    reset |= ((cmd & 0x04U) == 0U) ? GPIO_BSRR_BR8 : 0U;
    GPIOC->BSRR = set | reset;
}

uint8_t contactors_feedback(void)
{
    return (uint8_t)(GPIOC->IDR & 0x07U);
}

uint8_t charger_present(void)
{
    return (uint8_t)((GPIOC->IDR >> 3U) & 1U);
}

uint8_t hw_monitor_alarm(void)
{
    return (uint8_t)(((GPIOC->IDR >> 4U) & 1U) == 0U);
}

/* ---------------------------------------------------------------------- ADC */
void adc_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    GPIOA->MODER |= GPIO_MODER_MODER0;                      /* PA0 analog (IN0) */
    GPIOB->MODER |= GPIO_MODER_MODER0 | GPIO_MODER_MODER1;  /* PB0 IN8, PB1 IN9 */
    ADC->CCR = ADC_CCR_ADCPRE_0;                            /* PCLK2 / 4 = 21 MHz */
    ADC1->SMPR2 = (7U << ADC_SMPR2_SMP0_Pos);               /* 480 cycles: high-impedance sources */
    ADC1->SMPR2 |= (7U << ADC_SMPR2_SMP8_Pos) | (7U << ADC_SMPR2_SMP9_Pos);
    ADC1->CR2 = ADC_CR2_ADON;
}

float adc_read_volts(uint32_t channel)
{
    uint32_t acc = 0U;
    ADC1->SQR3 = channel;
    for (uint32_t i = 0U; i < 16U; i++) {
        ADC1->CR2 |= ADC_CR2_SWSTART;
        while ((ADC1->SR & ADC_SR_EOC) == 0U) {
        }
        acc += ADC1->DR & 0x0FFFU;
    }
    return ((float)acc / 16.0f) * (3.3f / 4095.0f);
}

/* ---------------------------------------------------------------------- CAN */
void can_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;
    GPIOA->MODER &= ~(GPIO_MODER_MODER11 | GPIO_MODER_MODER12);
    GPIOA->MODER |= GPIO_MODER_MODER11_1 | GPIO_MODER_MODER12_1;
    GPIOA->AFR[1] |= (9U << GPIO_AFRH_AFSEL11_Pos) | (9U << GPIO_AFRH_AFSEL12_Pos);

    CAN1->MCR |= CAN_MCR_INRQ;
    while ((CAN1->MSR & CAN_MSR_INAK) == 0U) {
    }
    CAN1->MCR &= ~CAN_MCR_SLEEP;
    CAN1->MCR |= CAN_MCR_ABOM | CAN_MCR_TXFP;               /* auto bus-off recovery, FIFO order */
    /* 42 MHz / 6 = 7 MHz time quanta; 1 + 11 + 2 = 14 tq -> 500 kbit/s, sample point 85.7 % */
    CAN1->BTR = (5U << CAN_BTR_BRP_Pos) | (10U << CAN_BTR_TS1_Pos) | (1U << CAN_BTR_TS2_Pos) | (0U << CAN_BTR_SJW_Pos);

    /* Filter 0: 32-bit identifier list, accept only the VCU command 0x100 into FIFO0 */
    CAN1->FMR |= CAN_FMR_FINIT;
    CAN1->FA1R &= ~CAN_FA1R_FACT0;
    CAN1->FS1R |= CAN_FS1R_FSC0;
    CAN1->FM1R |= CAN_FM1R_FBM0;
    CAN1->sFilterRegister[0].FR1 = (0x100U << 21U);
    CAN1->sFilterRegister[0].FR2 = (0x100U << 21U);
    CAN1->FFA1R &= ~CAN_FFA1R_FFA0;
    CAN1->FA1R |= CAN_FA1R_FACT0;
    CAN1->FMR &= ~CAN_FMR_FINIT;

    CAN1->MCR &= ~CAN_MCR_INRQ;
    while ((CAN1->MSR & CAN_MSR_INAK) != 0U) {
    }
}

int can_send(const can_frame_t *f)
{
    uint32_t box;
    if ((CAN1->TSR & CAN_TSR_TME0) != 0U) {
        box = 0U;
    } else if ((CAN1->TSR & CAN_TSR_TME1) != 0U) {
        box = 1U;
    } else if ((CAN1->TSR & CAN_TSR_TME2) != 0U) {
        box = 2U;
    } else {
        return 0;   /* all mailboxes busy: frame dropped, next period resends */
    }
    CAN_TxMailBox_TypeDef *mb = &CAN1->sTxMailBox[box];
    mb->TDTR = f->dlc & 0x0FU;
    mb->TDLR = (uint32_t)f->data[0] | ((uint32_t)f->data[1] << 8U) | ((uint32_t)f->data[2] << 16U) |
               ((uint32_t)f->data[3] << 24U);
    mb->TDHR = (uint32_t)f->data[4] | ((uint32_t)f->data[5] << 8U) | ((uint32_t)f->data[6] << 16U) |
               ((uint32_t)f->data[7] << 24U);
    mb->TIR = (f->id << CAN_TI0R_STID_Pos) | CAN_TI0R_TXRQ;
    return 1;
}

int can_receive_latest(uint32_t id, uint8_t data[8])
{
    int found = 0;
    while ((CAN1->RF0R & CAN_RF0R_FMP0) != 0U) {
        const CAN_FIFOMailBox_TypeDef *mb = &CAN1->sFIFOMailBox[0];
        const uint32_t rid = (mb->RIR >> CAN_RI0R_STID_Pos) & 0x7FFU;
        if ((rid == id) && ((mb->RDTR & CAN_RDT0R_DLC) == 8U)) {
            const uint32_t lo = mb->RDLR;
            const uint32_t hi = mb->RDHR;
            for (uint32_t i = 0U; i < 4U; i++) {
                data[i] = (uint8_t)(lo >> (8U * i));
                data[4U + i] = (uint8_t)(hi >> (8U * i));
            }
            found = 1;
        }
        CAN1->RF0R |= CAN_RF0R_RFOM0;   /* release the FIFO slot */
    }
    return found;
}

/* --------------------------------------------------------------------- IWDG */
void iwdg_init(void)
{
    IWDG->KR = 0x5555U;            /* unlock PR/RLR */
    IWDG->PR = 3U;                 /* LSI 32 kHz / 32 = 1 kHz */
    IWDG->RLR = 200U;              /* 200 ms */
    IWDG->KR = 0xCCCCU;            /* start (cannot be stopped) */
}

void iwdg_kick(void)
{
    IWDG->KR = 0xAAAAU;
}
