/*
 * filter.h
 * Filtracia merani: priemer za 20 ms, EMA
 * Zodpoveda: Kiraly
 */
#ifndef FILTER_H
#define FILTER_H

#include <stdint.h>
#include <stdbool.h>

#define FILTER_ALPHA_DEFAULT  0.5f

/* EMA: y += alpha * (x - y), jeden stav pre kazdy kanal */
typedef struct {
    float y;
    bool  valid;    /* false = prva vzorka nastavi y priamo */
} ema_t;

void  filter_init(void);

/* priemer n hodnot z buffra, kazda stride-ta (napr. jeden kanal z prekladanych dat) */
float filter_mean_u16(const volatile uint16_t *buf, uint32_t n, uint32_t stride);

void  filter_ema_reset(ema_t *f);
float filter_ema_step(ema_t *f, float x);

/* koeficient EMA, 0 < alpha <= 1 (1 = bez filtracie) */
bool  filter_set_alpha(float alpha);
float filter_get_alpha(void);

#endif /* FILTER_H */
