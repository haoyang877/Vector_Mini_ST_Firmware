#include "load_model.h"
#include "math_fast.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

void Biquad_Reset(BiquadFilterState *filter)
{
    if (filter != NULL)
    {
        filter->z1 = 0.0f;
        filter->z2 = 0.0f;
    }
}

void Biquad_ConfigureNotch(BiquadFilterState *filter, const BiquadStageConfig *cfg, float sample_hz)
{
    if (filter == NULL)
    {
        return;
    }
    memset(filter, 0, sizeof(*filter));
    if (cfg == NULL || !cfg->enabled || !(cfg->center_freq_hz > 1.0f) ||
        !(sample_hz > 2.2f * cfg->center_freq_hz))
    {
        return;
    }

    float q =
        (isfinite(cfg->quality_factor) && cfg->quality_factor >= 0.5f) ? cfg->quality_factor : 4.0f;
    float depth = MathFast_Clamp(cfg->notch_depth, 0.0f, 0.9f);
    float w0 = PLAT_TWO_PI * cfg->center_freq_hz / sample_hz;
    float sin_w0 = 0.0f;
    float cos_w0 = 1.0f;
    MathFast_SinCosQ15((uint16_t)(w0 * PLAT_RAD_TO_Q15 + 0.5f), &sin_w0, &cos_w0);
    float alpha = sin_w0 / (2.0f * q);
    float inv_a0 = 1.0f / (1.0f + alpha);

    /* 可调深度陷波双二阶系数：直流增益严格为 1.0，f0 处增益精确为 depth */
    filter->b0 = (1.0f + depth * alpha) * inv_a0;
    filter->b1 = (-2.0f * cos_w0) * inv_a0;
    filter->b2 = (1.0f - depth * alpha) * inv_a0;
    filter->a1 = (-2.0f * cos_w0) * inv_a0;
    filter->a2 = (1.0f - alpha) * inv_a0;
    filter->active = true;
}

void Biquad_ConfigureLowpass(BiquadFilterState *filter,
                             const BiquadStageConfig *cfg,
                             float sample_hz)
{
    if (filter == NULL)
    {
        return;
    }
    memset(filter, 0, sizeof(*filter));
    if (cfg == NULL || !cfg->enabled || !(cfg->center_freq_hz > 1.0f) ||
        !(sample_hz > 2.2f * cfg->center_freq_hz))
    {
        return;
    }

    float q = (isfinite(cfg->quality_factor) && cfg->quality_factor >= 0.3f) ? cfg->quality_factor
                                                                             : 0.70710678f;
    float w0 = PLAT_TWO_PI * cfg->center_freq_hz / sample_hz;
    float sin_w0 = 0.0f;
    float cos_w0 = 1.0f;
    MathFast_SinCosQ15((uint16_t)(w0 * PLAT_RAD_TO_Q15 + 0.5f), &sin_w0, &cos_w0);
    float alpha = sin_w0 / (2.0f * q);
    float inv_a0 = 1.0f / (1.0f + alpha);
    float one_minus_cos = 1.0f - cos_w0;

    filter->b0 = (0.5f * one_minus_cos) * inv_a0;
    filter->b1 = one_minus_cos * inv_a0;
    filter->b2 = filter->b0;
    filter->a1 = (-2.0f * cos_w0) * inv_a0;
    filter->a2 = (1.0f - alpha) * inv_a0;
    filter->active = true;
}

float Biquad_Step(BiquadFilterState *filter, float input)
{
    if (filter == NULL || !filter->active || !isfinite(input))
    {
        return input;
    }
    /* Transposed Direct Form II：单精度定点/浮点数值动态范围最优 */
    float out = filter->b0 * input + filter->z1;
    filter->z1 = filter->b1 * input - filter->a1 * out + filter->z2;
    filter->z2 = filter->b2 * input - filter->a2 * out;
    return out;
}

void LoadFilterBank_Configure(LoadFilterBank *bank, const LoadModel *load, float sample_hz)
{
    if (bank == NULL || load == NULL)
    {
        return;
    }
    Biquad_ConfigureNotch(&bank->notch[0], &load->notch[0], sample_hz);
    Biquad_ConfigureNotch(&bank->notch[1], &load->notch[1], sample_hz);
    Biquad_ConfigureLowpass(&bank->iq_lpf, &load->iq_lpf, sample_hz);
}

void LoadFilterBank_Reset(LoadFilterBank *bank)
{
    if (bank == NULL)
    {
        return;
    }
    Biquad_Reset(&bank->notch[0]);
    Biquad_Reset(&bank->notch[1]);
    Biquad_Reset(&bank->iq_lpf);
}

float LoadFilterBank_Step(LoadFilterBank *bank, float input)
{
    if (bank == NULL)
    {
        return input;
    }
    float y = Biquad_Step(&bank->notch[0], input);
    y = Biquad_Step(&bank->notch[1], y);
    y = Biquad_Step(&bank->iq_lpf, y);
    return y;
}
