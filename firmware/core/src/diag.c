/**
 * @file diag.c
 * @brief Fixed-size DTC store; the freeze frame is captured on first occurrence.
 */
#include <string.h>
#include "diag.h"

void diag_init(diag_t *d)
{
    (void)memset(d, 0, sizeof(*d));
}

const dtc_t *diag_find(const diag_t *d, uint16_t code)
{
    for (uint8_t i = 0U; i < d->n; i++) {
        if (d->dtc[i].code == code) {
            return &d->dtc[i];
        }
    }
    return 0;
}

void diag_report(diag_t *d, uint16_t code, float uptime_s, float soc, float v_min, float v_max,
                 float t_max, float current, int16_t cell)
{
    for (uint8_t i = 0U; i < d->n; i++) {
        if (d->dtc[i].code == code) {
            if (d->dtc[i].occurrences < 0xFFFFU) {
                d->dtc[i].occurrences++;
            }
            d->dtc[i].last_s = uptime_s;
            return;
        }
    }
    if (d->n >= BMS_MAX_DTC) {
        return;   /* store full: oldest entries are kept (first faults matter most) */
    }
    dtc_t *e = &d->dtc[d->n];
    e->code = code;
    e->occurrences = 1U;
    e->first_s = uptime_s;
    e->last_s = uptime_s;
    e->soc = soc;
    e->v_min = v_min;
    e->v_max = v_max;
    e->t_max = t_max;
    e->current = current;
    e->cell = cell;
    d->n++;
}
