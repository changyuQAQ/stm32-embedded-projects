/**
 * @file    foc_filter.c
 * @brief   一阶低通
 */

#include "foc_filter.h"
#include "foc_time.h"

void foc_lpf_init(foc_lpf_t *f, float tf, float x0)
{
    f->tf      = tf;
    f->y       = x0;
    f->last_us = foc_time_us();
}

void foc_lpf_reset(foc_lpf_t *f, float x0)
{
    f->y       = x0;
    f->last_us = foc_time_us();
}

float foc_lpf_step(foc_lpf_t *f, float x)
{
    uint32_t now = foc_time_us();
    float    dt  = foc_time_dt(now, f->last_us);
    float    alpha, out;

    f->last_us = now;

    if (dt <= 0.0f) dt = 0.0015f;
    else if (dt > 0.005f)
    {
        f->y = x;
        return x;
    }

    alpha = f->tf / (f->tf + dt);
    out   = alpha * f->y + (1.0f - alpha) * x;

    f->y = out;
    return out;
}
