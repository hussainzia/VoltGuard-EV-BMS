/**
 * @file system.c
 * @brief Clock tree: 8 MHz HSE (ST-LINK MCO on Nucleo-F446RE) -> PLL -> 168 MHz.
 *        PLLM=4, PLLN=168, PLLP=2, PLLQ=7 (48 MHz). AHB 168, APB1 42, APB2 84 MHz.
 */
#include "stm32f4xx.h"
#include "board.h"

uint32_t SystemCoreClock = 16000000U;

void SystemInit(void)
{
    RCC->CR |= RCC_CR_HSEON | RCC_CR_HSEBYP;               /* external 8 MHz clock input */
    while ((RCC->CR & RCC_CR_HSERDY) == 0U) {
    }
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    PWR->CR |= PWR_CR_VOS;                                   /* scale 1 */
    RCC->PLLCFGR = (4U << RCC_PLLCFGR_PLLM_Pos) | (168U << RCC_PLLCFGR_PLLN_Pos) |
                   (0U << RCC_PLLCFGR_PLLP_Pos) | RCC_PLLCFGR_PLLSRC_HSE | (7U << RCC_PLLCFGR_PLLQ_Pos);
    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0U) {
    }
    FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN | FLASH_ACR_LATENCY_5WS;
    RCC->CFGR = RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2 | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }
    SystemCoreClock = BOARD_SYSCLK_HZ;
}
