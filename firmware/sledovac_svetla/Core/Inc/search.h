/*
 * search.h
 * Vyhladavanie zdroja pri jeho strate
 *
 * Najprv kruh okolo poslednej polohy zdroja, potom cely rozsah po riadkoch.
 * Ked sa zdroj najde (lost = false), konci. Ked nie, vrati sa na polohu
 * s najvacsim S. Modul nepozna serva ani snimace: dostane S a polohu
 * a vrati, kam sa ma hlava natocit.
 */
#ifndef SEARCH_H
#define SEARCH_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    SEARCH_IDLE = 0,
    SEARCH_CIRCLE,      /* kruh okolo poslednej polohy */
    SEARCH_RASTER,      /* cely rozsah po riadkoch */
    SEARCH_RETURN,      /* navrat na najvacsie S */
    SEARCH_FOUND,       /* zdroj najdeny */
    SEARCH_DONE         /* nenajdeny, hlava stoji na najvacsom S */
} search_state_t;

typedef struct {
    float pan_min, pan_max;     /* [deg] */
    float tilt_min, tilt_max;   /* [deg] */
} search_limits_t;

void           search_init(void);
void           search_set_limits(const search_limits_t *lim);
void           search_start(float pan_deg, float tilt_deg);    /* posledna poloha zdroja */

/* kazdych 20 ms: S a lost zo snimacov, aktualna poloha -> ciel pre serva */
search_state_t search_step(float s, bool lost, float pan_now, float tilt_now,
                           float *pan_target, float *tilt_target);

search_state_t search_state(void);
uint32_t       search_time_ms(void);

#endif /* SEARCH_H */
