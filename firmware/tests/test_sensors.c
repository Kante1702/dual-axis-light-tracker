/*
 * test_sensors.c
 * Test sensors.c, filter.c a calib.c na PC (bez STM32): bloky ADC, EMA,
 * e_h/e_v, strata zdroja, zaznam surovych dat, kalibracia a Flash.
 *
 * Preklad a spustenie z priecinka firmware/tests:
 *   gcc -std=c11 -Wall -Wextra -DCALIB_HOST_TEST -I. -Isensors_host -I../sledovac_svetla/Core/Inc
 *       test_sensors.c ../sledovac_svetla/Core/Src/filter.c ../sledovac_svetla/Core/Src/calib.c
 *       -o test_sensors -lm
 *   ./test_sensors
 */
#include <stdio.h>
#include <string.h>
#include <math.h>

/* sensors.c sa preklada priamo sem, aby test videl buffer DMA */
#include "../sledovac_svetla/Core/Src/sensors.c"

#define PI_F 3.14159265f

/* ---------- nahrada hardveru ---------- */

int f_ht, f_tc, f_te, f_ovr, n_restart;     /* priznaky DMA a ADC, pozri sensors_host/main.h */

uint8_t mock_flash[2048];
bool    mock_flash_fail;
int     mock_flash_writes;

static fsm_mode_t stub_mode = MODE_MANUAL;
fsm_mode_t fsm_get_mode(void) { return stub_mode; }

/* naplni polovicu buffra rovnakymi hodnotami LH PH LD PD (+ volitelne 100 Hz)
 * a zavola prerusenie ako DMA */
static void block(int lh, int ph, int ld, int pd, float flicker)
{
    static int half;
    int v[4] = { lh, ph, ld, pd };

    for (uint32_t k = 0; k < SENSORS_BLOCK_LEN; k++) {
        for (uint32_t c = 0; c < SENSORS_NUM_CH; c++) {
            float f = flicker * sinf(2.0f * PI_F * 100.0f * (float)k / 1000.0f);
            adc_buf[half * BLOCK_WORDS + k * SENSORS_NUM_CH + c] = (uint16_t)((float)v[c] + f);
        }
    }
    if (half == 0) f_ht = 1; else f_tc = 1;
    half ^= 1;
    sensors_dma_irq();
}

/* prva polovica buffra, hodnota kanala rastie so vzorkou: c * 1000 + k */
static void block_ramp(void)
{
    for (uint32_t k = 0; k < SENSORS_BLOCK_LEN; k++) {
        for (uint32_t c = 0; c < SENSORS_NUM_CH; c++) {
            adc_buf[k * SENSORS_NUM_CH + c] = (uint16_t)(c * 1000u + k);
        }
    }
}

/* ---------- vyhodnotenie ---------- */

static int passed, failed;

static void check(const char *name, bool ok)
{
    if (ok) {
        passed++;
    } else {
        failed++;
        printf("CHYBA %s\n", name);
    }
}

static bool near(float a, float b) { return fabsf(a - b) < 1e-3f; }

static sensors_data_t get(void)
{
    sensors_data_t d;
    sensors_get(&d);
    return d;
}

/* ---------- testy ---------- */

static void test_start(void)
{
    calib_init();
    filter_init();
    sensors_init();
    sensors_data_t d = get();
    check("po starte seq 0", d.seq == 0u);
    check("po starte lost", d.lost);
    check("bez kalibracie vo Flash", !calib_from_flash());
}

static void test_e_signs(void)
{
    /* zdroj vlavo hore: najviac svetla na LH */
    block(3000, 1000, 1000, 500, 0.0f);
    sensors_data_t d = get();
    float S = (3000.0f + 1000.0f + 1000.0f + 500.0f) / 4095.0f;
    check("seq 1", d.seq == 1u);
    check("raw LH", near(d.raw[SENSORS_CH_LH], 3000.0f));
    check("ch LH", near(d.ch[SENSORS_CH_LH], 3000.0f / 4095.0f));
    check("S", near(d.S, S));
    check("e_h > 0 zdroj vlavo", near(d.e_h, ((3000.0f + 1000.0f) - (1000.0f + 500.0f)) / 4095.0f / S));
    check("e_v > 0 zdroj hore", near(d.e_v, ((3000.0f + 1000.0f) - (1000.0f + 500.0f)) / 4095.0f / S));
    check("najdeny", !d.lost);

    block(500, 1000, 1000, 3000, 0.0f);    /* EMA ide polovicou k novej hodnote */
    d = get();
    check("EMA alfa 0,5", near(d.ch[SENSORS_CH_LH], (3000.0f + 500.0f) / 2.0f / 4095.0f));

    filter_set_alpha(1.0f);
    block(500, 1000, 1000, 3000, 0.0f);    /* zdroj vpravo dole */
    d = get();
    check("e_h < 0 zdroj vpravo", d.e_h < 0.0f);
    check("e_v < 0 zdroj dole", d.e_v < 0.0f);
}

static void test_flicker(void)
{
    filter_set_alpha(1.0f);
    block(2000, 2000, 2000, 2000, 300.0f);
    sensors_data_t d = get();
    check("100 Hz sa v 20 ms priemere vyrusi", fabsf(d.raw[0] - 2000.0f) < 1.0f);
    check("rovnake svetlo e_h 0", near(d.e_h, 0.0f));
}

static void test_lost(void)
{
    filter_set_alpha(1.0f);
    block(200, 200, 200, 200, 0.0f);        /* S ~ 0,2 */
    sensors_data_t d = get();
    check("S < 0,3 strateny", d.lost);
    check("strateny e = 0", d.e_h == 0.0f && d.e_v == 0.0f);
    block(410, 410, 410, 410, 0.0f);        /* S ~ 0,4 */
    check("S 0,4 stale strateny", get().lost);
    block(600, 600, 600, 600, 0.0f);        /* S ~ 0,59 */
    check("S > 0,5 najdeny", !get().lost);
    block(410, 410, 410, 410, 0.0f);
    check("S 0,4 stale najdeny", !get().lost);

    check("SLOST zle poradie", !sensors_set_lost_thresholds(0.5f, 0.3f));
    check("SLOST nad 4", !sensors_set_lost_thresholds(1.0f, 5.0f));
    check("SLOST ok", sensors_set_lost_thresholds(0.3f, 0.5f));
    check("EMA 0", !filter_set_alpha(0.0f));
    check("EMA 1,5", !filter_set_alpha(1.5f));
    check("EMA 0,3", filter_set_alpha(0.3f) && near(filter_get_alpha(), 0.3f));
    filter_set_alpha(1.0f);
}

static void test_error(void)
{
    uint32_t seq = get().seq;
    f_ovr = 1;
    f_ht = 1;
    sensors_dma_irq();
    check("chyba ADC blok nespracuje", get().seq == seq);
    check("chyba ADC restart", sensors_error_count() == 1u && n_restart == 1);
}

static void test_raw(void)
{
    uint16_t v[4];

    check("RAW 0", !sensors_raw_capture(0));
    check("RAW nad 500", !sensors_raw_capture(SENSORS_RAW_MAX + 1u));
    check("RAW 30", sensors_raw_capture(30));
    check("RAW este nie je hotovy", !sensors_raw_ready() && !sensors_raw_get(0, v));

    block_ramp();
    f_ht = 1;
    sensors_dma_irq();                      /* 20 vzoriek z prvej polovice */
    check("RAW po 20 ms nie je hotovy", !sensors_raw_ready());

    block(1111, 2222, 3333, 4000, 0.0f);    /* druha polovica, dalsich 10 vzoriek */
    check("RAW po 30 vzorkach hotovy", sensors_raw_ready());
    check("RAW vzorka 0", sensors_raw_get(0, v) && v[0] == 0 && v[1] == 1000 && v[2] == 2000 && v[3] == 3000);
    check("RAW vzorka 19", sensors_raw_get(19, v) && v[0] == 19 && v[3] == 3019);
    check("RAW vzorka 20 z dalsieho bloku", sensors_raw_get(20, v) && v[0] == 1111 && v[3] == 4000);
    check("RAW vzorka 29", sensors_raw_get(29, v) && v[1] == 2222);
    check("RAW za koncom", !sensors_raw_get(30, v));

    check("novy RAW zrusi hotovy", sensors_raw_capture(5) && !sensors_raw_ready());
    block(1, 2, 3, 4, 0.0f);
    check("RAW 5 hotovy", sensors_raw_ready() && sensors_raw_get(4, v) && v[3] == 4 && !sensors_raw_get(5, v));
}

static void test_calib(void)
{
    filter_set_alpha(1.0f);
    memset(mock_flash, 0xFF, sizeof mock_flash);

    stub_mode = MODE_MANUAL;
    block(100, 100, 100, 100, 0.0f);
    check("CAL DARK mimo CALIB", !calib_capture_dark());
    check("CAL SAVE mimo CALIB", !calib_save());

    stub_mode = MODE_CALIB;
    check("CAL SAVE bez merania", !calib_save());
    check("CAL DARK", calib_capture_dark());
    block(150, 150, 150, 150, 0.0f);
    check("CAL BRIGHT malo svetla", !calib_capture_bright());
    check("CAL SAVE bez BRIGHT", !calib_save());
    block(3100, 3100, 3100, 3100, 0.0f);
    check("CAL BRIGHT", calib_capture_bright());

    check("pred SAVE stara kalibracia", near(calib_normalize(0, 1600.0f), 1600.0f / 4095.0f));

    mock_flash_fail = true;
    check("CAL SAVE zapis zlyhal", !calib_save());
    check("po zlyhani stara kalibracia", near(calib_normalize(0, 1600.0f), 1600.0f / 4095.0f));
    mock_flash_fail = false;

    int writes = mock_flash_writes;
    check("CAL SAVE", calib_save() && mock_flash_writes == writes + 1);
    check("po SAVE nova kalibracia", near(calib_normalize(0, 1600.0f), 0.5f));
    check("pod tmou 0", calib_normalize(1, 50.0f) == 0.0f);
    check("nad svetlom > 1", calib_normalize(2, 4000.0f) > 1.0f);
    check("kalibracia z Flash", calib_from_flash());
    check("druhy SAVE bez noveho merania", !calib_save());

    calib_init();                           /* ako po resete */
    check("po resete nacitana z Flash", calib_from_flash() && near(calib_normalize(3, 1600.0f), 0.5f));

    mock_flash[10] ^= 0x01;                 /* poskodeny zaznam */
    calib_init();
    check("poskodeny zaznam -> predvolena", !calib_from_flash() && near(calib_normalize(3, 1600.0f), 1600.0f / 4095.0f));

    block(100, 100, 100, 100, 0.0f);        /* nova tma, BRIGHT sa porovna s nou */
    check("CAL DARK 2", calib_capture_dark());
    block(180, 3000, 3000, 3000, 0.0f);
    check("CAL BRIGHT jeden kanal tmavy", !calib_capture_bright());
}

int main(void)
{
    test_start();
    test_e_signs();
    test_flicker();
    test_lost();
    test_error();
    test_raw();
    test_calib();

    printf("%d testov preslo, %d zlyhalo\n", passed, failed);
    return failed ? 1 : 0;
}
