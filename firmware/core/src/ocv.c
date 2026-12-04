/**
 * @file ocv.c
 * @brief Piecewise-linear OCV(SOC) table.
 *
 * A representative NMC/graphite curve at 25 degC in 5 % steps. It is not
 * taken from a specific datasheet; replace it with the characterised curve of
 * the production cell. Note the flat region between 20 % and 50 %: about
 * 4 mV per % SOC, which is what makes SOC hard to observe from voltage there.
 */
#include "ocv.h"

#define OCV_N 21

static const float k_ocv[OCV_N] = {
    3.000f, 3.450f, 3.550f, 3.600f, 3.630f, 3.660f, 3.680f, 3.700f, 3.720f, 3.740f, 3.760f,
    3.790f, 3.820f, 3.860f, 3.900f, 3.940f, 3.980f, 4.030f, 4.080f, 4.130f, 4.200f
};

static float clamp01(float x)
{
    return (x < 0.0f) ? 0.0f : ((x > 1.0f) ? 1.0f : x);
}

float ocv_from_soc(float soc)
{
    const float pos = clamp01(soc) * (float)(OCV_N - 1);
    int i = (int)pos;
    if (i >= (OCV_N - 1)) {
        i = OCV_N - 2;
    }
    const float frac = pos - (float)i;
    return k_ocv[i] + frac * (k_ocv[i + 1] - k_ocv[i]);
}

float ocv_slope(float soc)
{
    const float pos = clamp01(soc) * (float)(OCV_N - 1);
    int i = (int)pos;
    if (i >= (OCV_N - 1)) {
        i = OCV_N - 2;
    }
    return (k_ocv[i + 1] - k_ocv[i]) * (float)(OCV_N - 1);
}

float soc_from_ocv(float v)
{
    if (v <= k_ocv[0]) {
        return 0.0f;
    }
    if (v >= k_ocv[OCV_N - 1]) {
        return 1.0f;
    }
    int i = 0;
    while ((i < (OCV_N - 2)) && (v > k_ocv[i + 1])) {
        i++;
    }
    const float frac = (v - k_ocv[i]) / (k_ocv[i + 1] - k_ocv[i]);
    return ((float)i + frac) / (float)(OCV_N - 1);
}
