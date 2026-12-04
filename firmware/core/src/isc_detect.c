/**
 * @file isc_detect.c
 * @brief Internal short circuit detector (see isc_detect.h for the method).
 */
#include <math.h>
#include <string.h>
#include "isc_detect.h"
#include "ocv.h"

#define RIDGE           1.0e-6f   /* weak prior keeps Rm invertible             */
#define REST_I_A        2.0f      /* |I| below this counts as rest             */
#define RELAX_S         1800.0f   /* rest time before voltages are trusted     */
#define REBASE_H        24.0f
#define RHO_MAX         0.95f

static float clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

void isc_detect_init(isc_detect_t *d)
{
    (void)memset(d, 0, sizeof(*d));
    const float samples = ISC_FORGET_HOURS * 3600.0f / ISC_SAMPLE_PERIOD_S;
    d->lambda = 1.0f - 1.0f / samples;
    d->suspect = -1;
    d->rest_new = 1U;
    for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
        isc_cell_t *c = &d->cell[i];
        c->r00 = RIDGE;
        c->r11 = RIDGE;
        c->r22 = RIDGE;
        c->res_var = 1.0e-6f;
    }
}

void isc_detect_reset(isc_detect_t *d)
{
    for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
        d->cell[i].level = 0U;
        d->cell[i].pending_level = 0U;
        d->cell[i].pending_count = 0U;
        d->cell[i].rest_z = 0.0f;
        d->cell[i].rest_alarm = 0U;
    }
    (void)memset(d->thermal_flag, 0, sizeof(d->thermal_flag));
    d->risk = 0U;
    d->suspect = -1;
    d->detectors = 0U;
}

/* Solve the symmetric 3x3 system Rm*x = z by Cholesky; returns 0 on failure
 * and writes (Rm^-1)[2][2] for the drift's standard error. */
static int solve3(const isc_cell_t *c, float x[3], float *inv22)
{
    const float l00 = sqrtf(c->r00);
    if (!(l00 > 0.0f)) {
        return 0;
    }
    const float l10 = c->r01 / l00;
    const float l20 = c->r02 / l00;
    const float d11 = c->r11 - l10 * l10;
    if (!(d11 > 0.0f)) {
        return 0;
    }
    const float l11 = sqrtf(d11);
    const float l21 = (c->r12 - l20 * l10) / l11;
    const float d22 = c->r22 - l20 * l20 - l21 * l21;
    if (!(d22 > 0.0f)) {
        return 0;
    }
    const float l22 = sqrtf(d22);
    /* forward: L y = z */
    const float y0 = c->z0 / l00;
    const float y1 = (c->z1 - l10 * y0) / l11;
    const float y2 = (c->z2 - l20 * y0 - l21 * y1) / l22;
    /* back: L' x = y */
    x[2] = y2 / l22;
    x[1] = (y1 - l21 * x[2]) / l11;
    x[0] = (y0 - l10 * x[1] - l20 * x[2]) / l00;
    /* (Rm^-1)[2][2] = 1 / l22^2 because the last row of L^-1 is (.., .., 1/l22) */
    *inv22 = 1.0f / (l22 * l22);
    return 1;
}

static void rebase_time(isc_detect_t *d, float delta_h)
{
    /* New regressor t' = t - delta: phi' = A phi with A = [[1,0,0],[0,1,0],[-delta,0,1]]
     * so Rm' = A Rm A' and z' = A z. */
    for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
        isc_cell_t *c = &d->cell[i];
        const float r02 = c->r02 - delta_h * c->r00;
        const float r12 = c->r12 - delta_h * c->r01;
        const float r22 = c->r22 - 2.0f * delta_h * c->r02 + delta_h * delta_h * c->r00;
        c->r02 = r02;
        c->r12 = r12;
        c->r22 = r22;
        c->z2 = c->z2 - delta_h * c->z0;
    }
    d->t_h -= delta_h;
}

static void update_leak_estimators(isc_detect_t *d, const float *soc, float sample_s)
{
    float mean = 0.0f;
    for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
        mean += soc[i];
    }
    mean /= (float)BMS_NUM_CELLS;

    /* Forgetting is defined per nominal sample; scale it for longer samples so
     * the memory is a fixed span of *time*. */
    const float lam = powf(d->lambda, sample_s / ISC_SAMPLE_PERIOD_S);
    const float p0 = 1.0f;
    const float p1 = mean - 0.5f;
    const float p2 = d->t_h;

    for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
        isc_cell_t *c = &d->cell[i];
        const float r = soc[i] - mean;

        /* a-priori residual with the previous estimate (for noise statistics) */
        float th[3] = {0.0f, 0.0f, 0.0f};
        float inv22 = 0.0f;
        const int ok_prev = solve3(c, th, &inv22);
        if ((ok_prev != 0) && (d->history_h > 0.5f)) {
            const float e = r - (th[0] * p0 + th[1] * p1 + th[2] * p2);
            c->res_var = lam * c->res_var + (1.0f - lam) * e * e;
            c->res_cov1 = lam * c->res_cov1 + (1.0f - lam) * e * c->res_prev;
            c->res_prev = e;
        }

        /* information-form RLS with exponential forgetting */
        c->r00 = lam * c->r00 + p0 * p0;
        c->r01 = lam * c->r01 + p0 * p1;
        c->r02 = lam * c->r02 + p0 * p2;
        c->r11 = lam * c->r11 + p1 * p1;
        c->r12 = lam * c->r12 + p1 * p2;
        c->r22 = lam * c->r22 + p2 * p2;
        c->z0 = lam * c->z0 + p0 * r;
        c->z1 = lam * c->z1 + p1 * r;
        c->z2 = lam * c->z2 + p2 * r;

        if (solve3(c, th, &inv22) != 0) {
            c->b = th[2];
            c->leak_a = -c->b * BMS_CELL_CAPACITY_AH;
            /* Residuals are autocorrelated (SOC errors drift slowly), so the
             * naive variance under-states the uncertainty. Inflate by the
             * AR(1) factor (1 + rho) / (1 - rho). */
            float rho = (c->res_var > 0.0f) ? (c->res_cov1 / c->res_var) : 0.0f;
            rho = clampf(rho, 0.0f, RHO_MAX);
            const float var = c->res_var * (1.0f + rho) / (1.0f - rho);
            const float se_b = sqrtf(var * inv22);
            const float se_leak = se_b * BMS_CELL_CAPACITY_AH;
            c->leak_z = (se_leak > 0.0f) ? (c->leak_a / se_leak) : 0.0f;
        }
    }
}

/* Robust statistics across cells: median and scaled median absolute deviation.
 * Insertion sort of BMS_NUM_CELLS values (runs once per detector sample). */
static float median_of(float *v, uint32_t n)
{
    for (uint32_t i = 1U; i < n; i++) {
        const float x = v[i];
        uint32_t j = i;
        while ((j > 0U) && (v[j - 1U] > x)) {
            v[j] = v[j - 1U];
            j--;
        }
        v[j] = x;
    }
    return ((n % 2U) != 0U) ? v[n / 2U] : (0.5f * (v[(n / 2U) - 1U] + v[n / 2U]));
}

static void robust_center_scale(const float *x, float *med, float *sigma)
{
    float tmp[BMS_NUM_CELLS];
    for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
        tmp[i] = x[i];
    }
    const float m = median_of(tmp, BMS_NUM_CELLS);
    for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
        tmp[i] = fabsf(x[i] - m);
    }
    *med = m;
    *sigma = 1.4826f * median_of(tmp, BMS_NUM_CELLS);   /* = std-dev for Gaussian data */
}

/* Rest-period leak test. While parked no charge flows through the pack, so a
 * cell can only lose charge relative to the others by leaking (plus the tiny
 * natural self-discharge spread). Each rest period, once relaxed:
 *   - every cell's rest voltage (corrected for its known balancing bleed) is
 *     converted to SOC through the inverse OCV curve, relative to the pack mean;
 *   - a baseline is averaged over the first ISC_REST_BASE_N samples;
 *   - afterwards the drop D_i since the baseline is compared ACROSS cells with a
 *     robust z-score (median / MAD), so conditions that affect all cells (steep
 *     OCV at low SOC, temperature) raise the noise floor for everyone instead of
 *     producing false alarms;
 *   - a cell is flagged when its z-score exceeds ISC_MIN_Z and its implied leak
 *     D_i * Q / t_rest exceeds ISC_WARNING_A for ISC_CONFIRM_SAMPLES samples. */
static void update_rest_test(isc_detect_t *d, const float *bal_soc, const float *cell_v, uint8_t new_rest,
                             float sample_s)
{
    float x[BMS_NUM_CELLS];
    float mean = 0.0f;
    for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
        x[i] = soc_from_ocv(cell_v[i]) + bal_soc[i];
        mean += x[i];
    }
    mean /= (float)BMS_NUM_CELLS;
    if (new_rest != 0U) {
        d->rest_test_h = 0.0f;
    }
    uint8_t ready = 1U;
    float drop[BMS_NUM_CELLS];
    for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
        isc_cell_t *c = &d->cell[i];
        const float dev = x[i] - mean;
        if (new_rest != 0U) {
            c->dev_base = 0.0f;
            c->dev_now = dev;
            c->base_ready = 0U;
            c->rest_z = 0.0f;
        }
        c->dev_now += 0.2f * (dev - c->dev_now);          /* light smoothing */
        if (c->base_ready < ISC_REST_BASE_N) {
            c->base_ready++;
            c->dev_base += (dev - c->dev_base) / (float)c->base_ready;
            ready = 0U;
        }
        drop[i] = c->dev_base - c->dev_now;                /* SOC lost relative to the pack */
    }
    if (ready == 0U) {
        return;
    }
    d->rest_test_h += sample_s / 3600.0f;
    float med = 0.0f;
    float sig = 0.0f;
    robust_center_scale(drop, &med, &sig);
    const float floor_soc = 2.0e-4f;   /* 0.02 % SOC: below this nothing is resolvable */
    if (sig < floor_soc) {
        sig = floor_soc;
    }
    d->rest_z_max = 0.0f;
    for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
        isc_cell_t *c = &d->cell[i];
        const float z = (drop[i] - med) / sig;
        c->rest_z = z;   /* exported as the rest-test statistic */
        if (z > d->rest_z_max) {
            d->rest_z_max = z;
        }
        const float leak = (drop[i] - med) * BMS_CELL_CAPACITY_AH / fmaxf(d->rest_test_h, 0.25f);
        c->rest_leak_a = leak;
        if ((d->rest_test_h >= 1.0f) && (z >= ISC_MIN_Z) && (leak >= ISC_WARNING_A)) {
            c->rest_alarm = 1U;
        }
    }
}

static void update_thermal(isc_detect_t *d, const float *temp_c)
{
    const float alpha = ISC_SAMPLE_PERIOD_S / (ISC_DEV_BASELINE_TAU_H * 3600.0f);
    for (uint32_t k = 0U; k < BMS_NUM_TEMPS; k++) {
        const uint32_t mate = k ^ 1U;            /* the other sensor of the module */
        const float diff = temp_c[k] - temp_c[mate];
        const float excess = diff - d->t_sens_base[k];
        if (excess > ISC_THERMAL_DT_C) {
            d->thermal_flag[k] = 1U;
        } else if (excess < (0.5f * ISC_THERMAL_DT_C)) {
            d->t_sens_base[k] += alpha * (diff - d->t_sens_base[k]);
        } else {
            /* hold the baseline in the grey zone */
        }
    }
}

static void fuse(isc_detect_t *d)
{
    /* Cross-cell robust z-score of the leak estimates: a real short is an
     * outlier among 96 cells living in the same pack, while estimator errors
     * that grow in hard conditions grow for every cell. */
    float leaks[BMS_NUM_CELLS];
    for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
        leaks[i] = d->cell[i].leak_a;
    }
    float lmed = 0.0f;
    float lsig = 0.0f;
    robust_center_scale(leaks, &lmed, &lsig);
    if (lsig < 0.001f) {
        lsig = 0.001f;   /* 1 mA: resolution floor of the estimator */
    }
    uint8_t best = 0U;
    int16_t best_cell = -1;
    float best_leak = 0.0f;
    d->detectors = 0U;
    const float h = d->history_h;

    for (uint32_t i = 0U; i < BMS_NUM_CELLS; i++) {
        isc_cell_t *c = &d->cell[i];
        uint8_t lvl = 0U;
        uint8_t det = 0U;
        const float xz = (c->leak_a - lmed) / lsig;
        if ((c->leak_z >= ISC_MIN_Z) && (xz >= ISC_MIN_Z)) {
            if ((c->leak_a >= ISC_CRITICAL_A) && (h >= ISC_HISTORY_CRITICAL_H)) {
                lvl = 3U;
            } else if ((c->leak_a >= ISC_WARNING_A) && (h >= ISC_HISTORY_WARNING_H)) {
                lvl = 2U;
            } else if ((c->leak_a >= ISC_ADVISORY_A) && (h >= ISC_HISTORY_ADVISORY_H)) {
                lvl = 1U;
            } else {
                lvl = 0U;
            }
            if (lvl > 0U) {
                det |= 1U;
            }
        }
        if (c->rest_alarm != 0U) {
            det |= 2U;
            if (lvl < 2U) {
                lvl = 2U;
            }
        }
        const uint32_t sensor = i / BMS_CELLS_PER_TEMP;
        if (d->thermal_flag[sensor] != 0U) {
            det |= 4U;
            if (lvl >= 2U) {
                lvl = 3U;     /* leakage + local heat: thermal event developing */
            } else if (lvl < 1U) {
                lvl = 1U;     /* heat alone may be a sensor fault: advisory     */
            } else {
                /* keep */
            }
        }

        /* Confirmation: a new level must persist before it latches. */
        if (lvl > c->level) {
            if (lvl == c->pending_level) {
                if (c->pending_count < 255U) {
                    c->pending_count++;
                }
            } else {
                c->pending_level = lvl;
                c->pending_count = 1U;
            }
            if (c->pending_count >= ISC_CONFIRM_SAMPLES) {
                c->level = lvl;
            }
        } else {
            c->pending_count = 0U;
        }

        if ((c->level > best) || ((c->level == best) && (c->level > 0U) && (c->leak_a > best_leak))) {
            best = c->level;
            best_cell = (int16_t)i;
            best_leak = c->leak_a;
            d->detectors = det;
        }
    }
    d->risk = best;
    d->suspect = best_cell;
}

void isc_detect_step(isc_detect_t *d, const float *soc, const float *bal_soc, const float *cell_v,
                     const float *temp_c, float pack_current_a, float dt_s)
{
    const float dt = clampf(dt_s, 0.0f, 3600.0f);
    d->acc_s += dt;
    if (fabsf(pack_current_a) < REST_I_A) {
        d->rest_s += dt;
    } else {
        d->rest_s = 0.0f;
    }
    if (d->acc_s < ISC_SAMPLE_PERIOD_S) {
        return;
    }
    const float sample_s = d->acc_s;
    const float step_h = sample_s / 3600.0f;
    d->acc_s = 0.0f;
    d->t_h += step_h;
    d->history_h += step_h;
    if (d->t_h > REBASE_H) {
        rebase_time(d, REBASE_H);
    }

    update_leak_estimators(d, soc, sample_s);
    if (d->rest_s >= RELAX_S) {
        update_rest_test(d, bal_soc, cell_v, d->rest_new, sample_s);
        d->rest_new = 0U;
    } else {
        d->rest_new = 1U;
    }
    update_thermal(d, temp_c);
    fuse(d);
}
