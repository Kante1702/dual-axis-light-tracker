/*
 * search.c
 * Vyhladavanie zdroja pri jeho strate
 *
 * Hlava prechadza body drahy: najprv kruh okolo poslednej polohy,
 * potom cely rozsah po riadkoch. Na dalsi bod ide, az ked dosiahne
 * aktualny, takze nezalezi na rychlosti serv.
 */
#include "search.h"
#include <math.h>

#define TICK_MS      20u
#define ROW_DEG      30.0f      /* vzdialenost riadkov rastra */
#define REACHED_DEG  0.5f       /* bod je dosiahnuty */

/* body okolo poslednej polohy (posun pan, tilt v stupnoch): kruh s polomerom 30 deg */
static const float around[][2] = {
    { 30,   0}, { 21,  21}, {  0,  30}, {-21,  21},
    {-30,   0}, {-21, -21}, {  0, -30}, { 21, -21}, { 30,   0},
};
#define N_AROUND  (sizeof around / sizeof around[0])

static search_limits_t lim = { 10.0f, 170.0f, 0.0f, 90.0f };

static search_state_t state = SEARCH_IDLE;
static float    start_pan, start_tilt;     /* posledna poloha zdroja */
static unsigned wp_index;                   /* cislo aktualneho bodu */
static bool     from_right;                 /* raster zacina od pan_max */
static float    target_pan, target_tilt;
static float    best_s, best_pan, best_tilt;
static uint32_t ticks;

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* i-ty bod drahy, false = draha skoncila */
static bool waypoint(unsigned i, float *pan, float *tilt)
{
    if (i < N_AROUND) {
        *pan  = start_pan  + around[i][0];
        *tilt = start_tilt + around[i][1];
    } else {
        unsigned j    = i - N_AROUND;
        unsigned row  = j / 2;
        unsigned rows = (unsigned)ceilf((lim.tilt_max - lim.tilt_min) / ROW_DEG) + 1;
        if (row >= rows) return false;
        bool right = ((j % 2) != (row % 2)) != from_right;   /* riadky tam a spat */
        *pan  = right ? lim.pan_max : lim.pan_min;
        *tilt = lim.tilt_min + (float)row * ROW_DEG;
    }
    *pan  = clampf(*pan,  lim.pan_min,  lim.pan_max);
    *tilt = clampf(*tilt, lim.tilt_min, lim.tilt_max);
    return true;
}

void search_init(void)
{
    state = SEARCH_IDLE;
    ticks = 0;
}

void search_set_limits(const search_limits_t *l)
{
    lim = *l;
}

void search_start(float pan_deg, float tilt_deg)
{
    start_pan  = clampf(pan_deg,  lim.pan_min,  lim.pan_max);
    start_tilt = clampf(tilt_deg, lim.tilt_min, lim.tilt_max);
    from_right = start_pan > (lim.pan_min + lim.pan_max) / 2;   /* raster od blizsieho kraja */
    wp_index = 0;
    waypoint(0, &target_pan, &target_tilt);
    best_s = -1.0f;
    ticks = 0;
    state = SEARCH_CIRCLE;
}

search_state_t search_step(float s, bool lost, float pan_now, float tilt_now,
                           float *pan_target, float *tilt_target)
{
    if (state == SEARCH_IDLE || state == SEARCH_FOUND || state == SEARCH_DONE) {
        *pan_target = pan_now;
        *tilt_target = tilt_now;
        return state;
    }
    ticks++;

    if (!lost) {                                /* zdroj je znova videt */
        state = SEARCH_FOUND;
        *pan_target = pan_now;
        *tilt_target = tilt_now;
        return state;
    }

    if (s > best_s) {                           /* zapamatat najvacsie S */
        best_s = s;
        best_pan = pan_now;
        best_tilt = tilt_now;
    }

    bool reached = fabsf(pan_now - target_pan) < REACHED_DEG &&
                   fabsf(tilt_now - target_tilt) < REACHED_DEG;
    if (reached) {
        if (state == SEARCH_RETURN) {
            state = SEARCH_DONE;
        } else if (waypoint(++wp_index, &target_pan, &target_tilt)) {
            state = wp_index < N_AROUND ? SEARCH_CIRCLE : SEARCH_RASTER;
        } else {                                /* nenasiel, navrat na najvacsie S */
            state = SEARCH_RETURN;
            target_pan = best_pan;
            target_tilt = best_tilt;
        }
    }

    *pan_target = target_pan;
    *tilt_target = target_tilt;
    return state;
}

search_state_t search_state(void)
{
    return state;
}

uint32_t search_time_ms(void)
{
    return ticks * TICK_MS;
}
