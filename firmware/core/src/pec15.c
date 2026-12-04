/**
 * @file pec15.c
 * @brief Bitwise CRC-15 (kept table-free: 8 bytes per frame, code size matters more).
 */
#include "pec15.h"

uint16_t pec15(const uint8_t *data, uint32_t len)
{
    uint16_t rem = 0x0010U;
    for (uint32_t i = 0U; i < len; i++) {
        for (int32_t b = 7; b >= 0; b--) {
            const uint16_t fb = (uint16_t)(((uint32_t)data[i] >> (uint32_t)b) & 1U) ^ (uint16_t)((rem >> 14U) & 1U);
            rem = (uint16_t)((uint16_t)(rem << 1U) & 0x7FFFU);
            if (fb != 0U) {
                rem ^= 0x4599U;
            }
        }
    }
    return (uint16_t)(rem << 1U);
}
