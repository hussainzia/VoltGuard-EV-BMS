/**
 * @file diag.h
 * @brief Diagnostic trouble codes (DTC) with freeze-frame data.
 */
#ifndef DIAG_H
#define DIAG_H

#include <stdint.h>
#include "bms_config.h"

typedef struct {
    uint16_t code;          /* 0x0A00 + fault bit index, 0x0B00 + ISC risk level */
    uint16_t occurrences;
    float    first_s;       /* BMS uptime when first seen */
    float    last_s;
    /* freeze frame */
    float    soc;
    float    v_min, v_max, t_max, current;
    int16_t  cell;
} dtc_t;

typedef struct {
    dtc_t   dtc[BMS_MAX_DTC];
    uint8_t n;
} diag_t;

void diag_init(diag_t *d);
void diag_report(diag_t *d, uint16_t code, float uptime_s, float soc, float v_min, float v_max,
                 float t_max, float current, int16_t cell);
const dtc_t *diag_find(const diag_t *d, uint16_t code);

#endif /* DIAG_H */
