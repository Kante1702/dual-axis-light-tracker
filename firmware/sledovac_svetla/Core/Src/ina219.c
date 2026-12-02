/*
 * ina219.c
 * INA219 cez I2C1: napatie, prud, vykon a energia panelu
 *
 * Prud sa pocita z napatia na bocniku (I = U_bocnik / R), nie z registra
 * prudu. Kalibracny register sa preto nepouziva a hodnoty su spravne aj
 * vtedy, ked sa modul medzicasom resetuje (kalibracia by sa stratila).
 * Rozlisenie je rovnake: 10 uV / 0,1 ohm = 0,1 mA.
 */
#include "ina219.h"
#include "comm_hooks.h"

/* ---------- registre a nastavenia ---------- */

#define REG_CONFIG      0x00u
#define REG_SHUNT       0x01u       /* 10 uV / LSB, so znamienkom */
#define REG_BUS         0x02u       /* bity 15..3, 4 mV / LSB */

/* 0x019F: zbernica 16 V, PGA /1 (+-40 mV), 12 bit, oba kanaly kontinualne */
#define CONFIG_VALUE    0x019Fu

#define R_SHUNT_OHM     0.1f
#define EMA_ALPHA       0.2f        /* filter prudu, pri 50 Hz cca 90 ms */
#define RETRY_TICKS     50u         /* ked modul neodpoveda, skusi to znova po 1 s */

/* ---------- pristup k I2C ---------- */

#ifdef INA219_HOST_TEST
#include "ina219_host_hw.h"         /* nahrada I2C pre test na PC */
#else
#include "main.h"

#define I2C_TIMEOUT_MS  2u          /* max. cakanie na jeden krok prenosu */

/*
 * Casovy limit podla SysTicku (LL_Init1msTick ho nastavil na 1 ms).
 * Priznak COUNTFLAG sa nastavi kazdu ms a citanim sa vymaze.
 * Pocitanie priechodov slucky by bolo bez optimalizacie (-O0) prilis pomale.
 */
static bool timed_out(uint32_t *ms)
{
    if (SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) (*ms)++;
    return *ms >= I2C_TIMEOUT_MS;
}

/* po chybe: ukonci prenos, vymaz priznaky, pri zaseknuti resetuj periferiu */
static void i2c_recover(void)
{
    uint32_t ms = 0;
    LL_I2C_GenerateStopCondition(I2C1);
    while (!LL_I2C_IsActiveFlag_STOP(I2C1) && !timed_out(&ms)) { }
    LL_I2C_ClearFlag_NACK(I2C1);
    LL_I2C_ClearFlag_STOP(I2C1);
    LL_I2C_ClearFlag_BERR(I2C1);
    LL_I2C_ClearFlag_ARLO(I2C1);
    if (LL_I2C_IsActiveFlag_BUSY(I2C1)) {
        LL_I2C_Disable(I2C1);
        LL_I2C_Enable(I2C1);
    }
}

/* caka na priznak, pri NACK alebo timeoute vrati false */
static bool i2c_wait(uint32_t (*flag)(const I2C_TypeDef *))
{
    uint32_t ms = 0;
    while (!timed_out(&ms)) {
        if (flag(I2C1)) return true;
        if (LL_I2C_IsActiveFlag_NACK(I2C1)) return false;
    }
    return false;
}

/* zbernica obsadena (napr. bez modulu a pull-up odporov) -> hned chyba */
static bool i2c_bus_free(void)
{
    if (!LL_I2C_IsActiveFlag_BUSY(I2C1)) return true;
    i2c_recover();
    return false;
}

static bool hw_write16(uint8_t addr, uint8_t reg, uint16_t value)
{
    if (!i2c_bus_free()) return false;
    LL_I2C_ClearFlag_STOP(I2C1);
    LL_I2C_HandleTransfer(I2C1, (uint32_t)addr << 1, LL_I2C_ADDRSLAVE_7BIT, 3,
                          LL_I2C_MODE_AUTOEND, LL_I2C_GENERATE_START_WRITE);
    const uint8_t bytes[3] = { reg, (uint8_t)(value >> 8), (uint8_t)value };
    for (int i = 0; i < 3; i++) {
        if (!i2c_wait(LL_I2C_IsActiveFlag_TXIS)) { i2c_recover(); return false; }
        LL_I2C_TransmitData8(I2C1, bytes[i]);
    }
    if (!i2c_wait(LL_I2C_IsActiveFlag_STOP)) { i2c_recover(); return false; }
    LL_I2C_ClearFlag_STOP(I2C1);
    return true;
}

static bool hw_read16(uint8_t addr, uint8_t reg, uint16_t *value)
{
    if (!i2c_bus_free()) return false;
    LL_I2C_ClearFlag_STOP(I2C1);

    /* zapis cisla registra, bez STOP */
    LL_I2C_HandleTransfer(I2C1, (uint32_t)addr << 1, LL_I2C_ADDRSLAVE_7BIT, 1,
                          LL_I2C_MODE_SOFTEND, LL_I2C_GENERATE_START_WRITE);
    if (!i2c_wait(LL_I2C_IsActiveFlag_TXIS)) { i2c_recover(); return false; }
    LL_I2C_TransmitData8(I2C1, reg);
    if (!i2c_wait(LL_I2C_IsActiveFlag_TC)) { i2c_recover(); return false; }

    /* opakovany START a citanie 2 bajtov, potom automaticky STOP */
    LL_I2C_HandleTransfer(I2C1, (uint32_t)addr << 1, LL_I2C_ADDRSLAVE_7BIT, 2,
                          LL_I2C_MODE_AUTOEND, LL_I2C_GENERATE_START_READ);
    uint8_t b[2];
    for (int i = 0; i < 2; i++) {
        if (!i2c_wait(LL_I2C_IsActiveFlag_RXNE)) { i2c_recover(); return false; }
        b[i] = LL_I2C_ReceiveData8(I2C1);
    }
    if (!i2c_wait(LL_I2C_IsActiveFlag_STOP)) { i2c_recover(); return false; }
    LL_I2C_ClearFlag_STOP(I2C1);

    *value = (uint16_t)((b[0] << 8) | b[1]);
    return true;
}
#endif

/* ---------- stav ---------- */

static ina219_data_t data;
static bool     filter_started;
static uint32_t retry_ticks;
static uint32_t errors;

/* ---------- verejne funkcie ---------- */

bool ina219_init(void)
{
    uint16_t cfg;

    data.ok = hw_write16(INA219_ADDR, REG_CONFIG, CONFIG_VALUE)
           && hw_read16(INA219_ADDR, REG_CONFIG, &cfg)
           && cfg == CONFIG_VALUE;          /* overi, ze odpoveda naozaj INA219 */
    if (!data.ok) errors++;
    filter_started = false;
    retry_ticks = 0;
    return data.ok;
}

void ina219_update(float dt_s, bool integrate)
{
    if (!data.ok) {
        data.u_v = data.i_ma = data.p_mw = 0.0f;
        if (++retry_ticks >= RETRY_TICKS) ina219_init();
        return;
    }

    uint16_t shunt_raw, bus_raw;
    if (!hw_read16(INA219_ADDR, REG_SHUNT, &shunt_raw) ||
        !hw_read16(INA219_ADDR, REG_BUS, &bus_raw)) {
        errors++;
        data.ok = false;
        retry_ticks = 0;
        return;
    }

    float u_shunt = (float)(int16_t)shunt_raw * 10e-6f;        /* V */
    float u_bus   = (float)(bus_raw >> 3) * 4e-3f;               /* V */
    float i_a     = u_shunt / R_SHUNT_OHM;
    float u_panel = u_bus + u_shunt;
    float p_w     = u_panel * i_a;

    float i_ma = i_a * 1000.0f;
    if (!filter_started) {
        data.i_ma = i_ma;
        filter_started = true;
    } else {
        data.i_ma += EMA_ALPHA * (i_ma - data.i_ma);
    }

    data.u_v  = u_panel;
    data.p_mw = p_w * 1000.0f;
    if (integrate) data.e_j += p_w * dt_s;       /* nefiltrovany vykon, aby integral nemal oneskorenie */
}

void ina219_get(ina219_data_t *out)
{
    *out = data;
}

bool ina219_reset_energy(void)
{
    data.e_j = 0.0f;
    return true;
}

uint32_t ina219_error_count(void)
{
    return errors;
}
