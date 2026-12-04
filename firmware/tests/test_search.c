/*
 * test_search.c
 * Test a simulacia vyhladavania na PC.
 *
 * Model: serva s rychlostou VMAX a snimace S = 4 * cos(g)^K, kde g je uhol
 * medzi smerom hlavy a zdrojom. K = 4,7 je siroke zorne pole, K = 12 uzke.
 * Strata zdroja ako u Kiralyho: lost pri S < 0,3, najdeny pri S > 0,5.
 *
 * Preklad a spustenie z priecinka firmware/tests:
 *   gcc -std=c11 -Wall -Wextra -I. -I../sledovac_svetla/Core/Inc
 *       test_search.c ../sledovac_svetla/Core/Src/search.c -o test_search -lm
 *   ./test_search              testy a cas najdenia
 *   ./test_search path P T     draha do search_path.csv, zdroj v (P, T)
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "search.h"

static float k_view = 4.7f;     /* sirka zorneho pola */
static float vmax = 90.0f;    /* rychlost serv [deg/s] */

/* ---------- model ---------- */

static float cos_angle(float p1, float t1, float p2, float t2)
{
    const float r = 3.14159265f / 180.0f;
    return cosf(t1 * r) * cosf(t2 * r) * cosf((p1 - p2) * r) + sinf(t1 * r) * sinf(t2 * r);
}

static float sensor_s(float pan, float tilt, float src_pan, float src_tilt)
{
    float c = cos_angle(pan, tilt, src_pan, src_tilt);
    return c <= 0.0f ? 0.0f : 4.0f * powf(c, k_view);
}

static float move(float x, float target)
{
    float step = vmax * 0.02f;
    if (fabsf(target - x) <= step) return target;
    return target > x ? x + step : x - step;
}

/* vyhladavanie z (p0, t0), zdroj v (src_pan, src_tilt); vrati cas [s], -1 = nenajdeny */
static float run(float p0, float t0, float src_pan, float src_tilt, float s_scale, FILE* out)
{
    float pan = p0, tilt = t0, tp, tt;
    bool lost = true;
    search_start(p0, t0);
    for (int i = 0; i < 3000; i++) {
        float s = s_scale * sensor_s(pan, tilt, src_pan, src_tilt);
        if (lost && s > 0.5f) lost = false;
        else if (!lost && s < 0.3f) lost = true;

        search_state_t st = search_step(s, lost, pan, tilt, &tp, &tt);
        if (out) fprintf(out, "%d,%.2f,%.2f,%d\n", i * 20, pan, tilt, (int)st);
        if (st == SEARCH_FOUND) return search_time_ms() / 1000.0f;
        if (st == SEARCH_DONE) return -1.0f;
        pan = move(pan, tp);
        tilt = move(tilt, tt);
    }
    return -1.0f;
}

/* ---------- testy ---------- */

static int passed, failed;

static void check(const char* name, bool ok)
{
    if (ok) passed++;
    else { failed++; printf("CHYBA %s\n", name); }
}

static void test_basic(void)
{
    float tp, tt;
    search_init();
    check("po init IDLE", search_step(0, true, 50, 20, &tp, &tt) == SEARCH_IDLE);

    search_start(90, 45);
    check("zdroj hned videt", search_step(3, false, 90, 45, &tp, &tt) == SEARCH_FOUND);

    /* bez zdroja: ciele v rozsahu a na konci DONE */
    search_limits_t lim = { 40, 140, 10, 60 };
    search_set_limits(&lim);
    search_start(130, 15);
    float pan = 130, tilt = 15;
    bool ok = true;
    for (int i = 0; i < 1000 && search_state() != SEARCH_DONE; i++) {
        search_step(0, true, pan, tilt, &tp, &tt);
        ok &= tp >= 40 && tp <= 140 && tt >= 10 && tt <= 60;
        pan = tp;
        tilt = tt;
    }
    check("ciele v rozsahu", ok);
    check("bez zdroja DONE", search_state() == SEARCH_DONE);
    search_limits_t def = { 10, 170, 0, 90 };
    search_set_limits(&def);

    /* slaby zdroj (S stale pod prahom): navrat na najvacsie S */
    run(90, 45, 150, 70, 0.1f, NULL);
    check("slaby zdroj DONE", search_state() == SEARCH_DONE);
}

static void test_times(void)
{
    const float views[] = { 4.7f, 12.0f };
    const float starts[][2] = { {90, 45}, {30, 20}, {150, 70}, {60, 0}, {120, 90} };

    for (int v = 0; v < 2; v++) {
        k_view = views[v];
        float worst = 0, sum = 0;
        int n = 0, found = 0;
        for (int k = 0; k < 5; k++) {
            for (float p = 10; p <= 170; p += 10) {
                for (float t = 0; t <= 90; t += 10) {
                    if (sensor_s(starts[k][0], starts[k][1], p, t) >= 0.3f) continue;  /* nie je strateny */
                    float time = run(starts[k][0], starts[k][1], p, t, 1.0f, NULL);
                    n++;
                    if (time >= 0) {
                        found++;
                        sum += time;
                        if (time > worst) worst = time;
                    }
                }
            }
        }
        printf("zorne pole K = %4.1f: najdene %d/%d, priemer %.2f s, najhorsi %.2f s\n",
            k_view, found, n, sum / found, worst);
        check("vsetky najdene", found == n);
        check("najhorsi do 10 s", worst <= 10.0f);
    }
}

int main(int argc, char** argv)
{
    search_init();

    if (argc == 4 && strcmp(argv[1], "path") == 0) {
        k_view = 12.0f;
        FILE* f = fopen("search_path.csv", "w");
        if (!f) return 1;
        fprintf(f, "t_ms,pan,tilt,state\n");
        float t = run(90, 45, (float)atof(argv[2]), (float)atof(argv[3]), 1.0f, f);
        fclose(f);
        printf("zdroj (%s, %s): %.2f s, draha v search_path.csv\n", argv[2], argv[3], t);
        return 0;
    }

    test_basic();
    test_times();

    printf("\n%d testov preslo, %d zlyhalo\n", passed, failed);
    return failed == 0 ? 0 : 1;
}