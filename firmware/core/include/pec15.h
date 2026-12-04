/**
 * @file pec15.h
 * @brief Packet error code of the LTC681x isoSPI protocol (CRC-15, poly 0x4599,
 *        seed 0x0010, transmitted as remainder << 1). Identical to the hardware
 *        implementation in rtl/src/vg_pec15.v.
 */
#ifndef PEC15_H
#define PEC15_H

#include <stdint.h>

uint16_t pec15(const uint8_t *data, uint32_t len);

#endif /* PEC15_H */
