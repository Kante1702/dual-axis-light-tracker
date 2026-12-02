/*
 * test_ina219.c
 * Test ina219.c na PC (bez STM32 a bez modulu): prepocty, filter, energia, chyby.
 *
 * Preklad a spustenie z priecinka firmware/tests:
 *   gcc -std=c11 -Wall -Wextra -DINA219_HOST_TEST -I. -I../sledovac_svetla/Core/Inc
 *       test_ina219.c ../sledovac_svetla/Core/Src/ina219.c -o test_ina219
 *   ./test_ina219
 */
#include <math.h>
#include <stdio.h>
#include "ina219.h"

 /* ---------- simulovany modul ---------- */

uint16_t mock_reg[8];
bool     mock_present;
uint8_t  mock_last_addr;
int      mock_reads;

/* nastavi registre podla napatia na zbernici [V] a prudu [mA] */
static void set_meas(float u_bus, float i_ma)
{
    float u_shunt_uv = i_ma * 1e-3f * 0.1f * 1e6f;          /* uV */
    mock_reg[1] = (uint16_t)(int16_t)lroundf(u_shunt_uv / 10.0f);
    mock_reg[2] = (uint16_t)((lroundf(u_bus / 4e-3f) << 3) | 0x2u);   /* CNVR = 1 */
}

/* ---------- vyhodnotenie ---------- */

static int passed, failed;

static void check(const char* name, bool ok)
{
    if (ok) passed++;
    else { failed++; printf("CHYBA %s\n", name); }
}

static void check_near(const char* name, float got, float exp, float tol)
{
    if (fabsf(got - exp) <= tol) passed++;
    else { failed++; printf("CHYBA %s: ocakavane %.4f, dostal %.4f\n", name, exp, got); }
}

static ina219_data_t get(void)
{
    ina219_data_t d;
    ina219_get(&d);
    return d;
}

/* ---------- testy ---------- */

static void test_missing(void)
{
    mock_present = false;
    check("bez modulu init vrati false", !ina219_init());
    check("bez modulu ok = false", !get().ok);
    check("chyba zapocitana", ina219_error_count() == 1);

    ina219_update(0.02f, true);
    check("bez modulu nuly", get().u_v == 0.0f && get().i_ma == 0.0f && get().p_mw == 0.0f);

    /* modul sa pripoji, po 1 s (50 tickov) sa znova inicializuje */
    mock_present = true;
    mock_reg[0] = 0x399F;               /* hodnota po resete INA219 */
    set_meas(5.0f, 100.0f);
    for (int i = 0; i < 48; i++) ina219_update(0.02f, true);
    check("este necaka 1 s", !get().ok);
    ina219_update(0.02f, true);
    check("po 1 s sa pripojil", get().ok);
    check("config zapisany", mock_reg[0] == 0x019F);
    check("adresa 0x40", mock_last_addr == 0x40);
}

static void test_conversion(void)
{
    mock_present = true;
    check("init ok", ina219_init());

    set_meas(5.12f, 142.3f);
    ina219_update(0.02f, false);
    ina219_data_t d = get();
    /* napatie panelu = zbernica + bocnik = 5,12 + 0,01423 */
    check_near("napatie panelu", d.u_v, 5.13423f, 0.005f);
    check_near("prud", d.i_ma, 142.3f, 0.1f);
    check_near("vykon", d.p_mw, 5.13423f * 142.3f, 1.0f);
    check("bez integracie energia 0", d.e_j == 0.0f);

    /* zaporny prud (panel v tme, spatny prud) */
    ina219_init();
    set_meas(0.5f, -2.0f);
    ina219_update(0.02f, false);
    check_near("zaporny prud", get().i_ma, -2.0f, 0.1f);

    /* plny rozsah: 40 mV na bocniku = 400 mA */
    ina219_init();
    mock_reg[1] = 4000;
    mock_reg[2] = (uint16_t)(1500u << 3);
    ina219_update(0.02f, false);
    check_near("400 mA", get().i_ma, 400.0f, 0.1f);
    check_near("6 V", get().u_v, 6.04f, 0.001f);
}

static void test_filter(void)
{
    ina219_init();
    set_meas(5.0f, 100.0f);
    ina219_update(0.02f, false);
    check_near("prvy vzorka bez filtra", get().i_ma, 100.0f, 0.1f);

    set_meas(5.0f, 200.0f);
    ina219_update(0.02f, false);
    check_near("EMA alfa 0,2", get().i_ma, 120.0f, 0.2f);
    for (int i = 0; i < 40; i++) ina219_update(0.02f, false);
    check_near("EMA sa ustali", get().i_ma, 200.0f, 0.5f);
    check_near("vykon bez filtra", get().p_mw, 5.02f * 200.0f, 1.0f);
}

static void test_energy(void)
{
    ina219_init();
    ina219_reset_energy();
    set_meas(5.0f, 100.0f);             /* P = 5,01 V * 0,1 A = 0,501 W */

    for (int i = 0; i < 500; i++) ina219_update(0.02f, true);      /* 10 s */
    check_near("energia 10 s", get().e_j, 5.01f, 0.01f);

    for (int i = 0; i < 100; i++) ina219_update(0.02f, false);
    check_near("bez integracie sa nemeni", get().e_j, 5.01f, 0.01f);

    check("PV RESET", ina219_reset_energy() && get().e_j == 0.0f);
}

static void test_lost(void)
{
    ina219_init();
    set_meas(5.0f, 100.0f);
    ina219_reset_energy();
    ina219_update(0.02f, true);
    uint32_t err = ina219_error_count();

    mock_present = false;               /* odpojeny vodic */
    ina219_update(0.02f, true);
    check("vypadok zisteny", !get().ok);
    check("vypadok zapocitany", ina219_error_count() == err + 1);
    float e = get().e_j;
    for (int i = 0; i < 10; i++) ina219_update(0.02f, true);
    check("pocas vypadku sa energia nemeni", get().e_j == e);
    check("pocas vypadku nuly", get().i_ma == 0.0f);

    mock_present = true;
    for (int i = 0; i < 50; i++) ina219_update(0.02f, true);
    check("po vypadku sa znova pripoji", get().ok);
}

int main(void)
{
    test_missing();
    test_conversion();
    test_filter();
    test_energy();
    test_lost();

    printf("\n%d testov preslo, %d zlyhalo\n", passed, failed);
    return failed == 0 ? 0 : 1;
}