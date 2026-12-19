/*
 * filter.c
 * Filtracia merani: priemer za 20 ms, EMA
 * Zodpoveda: Kiraly
 *
 * Priemer cez 20 ms (20 vzoriek pri 1 kHz) potlaci blikanie LED lamp na 100 Hz,
 * lebo 20 ms su presne 2 periody. EMA potom vyhladi zvysny sum.
 * Oneskorenie EMA pri periode 20 ms je priblizne 20 ms * (1 - alpha) / alpha.
 */
#include "main.h"
#include "filter.h"
#include "comm_hooks.h"     /* kontrola parametrov funkcii volanych z comm.c */

static volatile float alpha = FILTER_ALPHA_DEFAULT;

void filter_init(void)
{
    alpha = FILTER_ALPHA_DEFAULT;
}

float filter_mean_u16(const volatile uint16_t *buf, uint32_t n, uint32_t stride)
{
    uint32_t sum = 0;
    uint32_t i;

    if (n == 0u) {
        return 0.0f;
    }
    for (i = 0; i < n; i++) {
        sum += buf[i * stride];
    }
    return (float)sum / (float)n;
}

void filter_ema_reset(ema_t *f)
{
    f->y = 0.0f;
    f->valid = false;
}

float filter_ema_step(ema_t *f, float x)
{
    if (!f->valid) {
        f->y = x;
        f->valid = true;
    } else {
        f->y += alpha * (x - f->y);
    }
    return f->y;
}

bool filter_set_alpha(float a)
{
    if (!(a > 0.0f) || a > 1.0f) {
        return false;
    }
    alpha = a;
    return true;
}

float filter_get_alpha(void)
{
    return alpha;
}
