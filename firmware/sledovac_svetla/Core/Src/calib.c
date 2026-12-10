/*
 * calib.c
 * Kalibracia snimacov (tma / referencne svetlo), ulozenie do Flash
 * Zodpoveda: Kiraly
 *
 * Kalibracia sa uklada do poslednej 2 kB stranky Flash (0x0800F800).
 * Linker skript ma preto FLASH skratenu na 62K, aby tam nedal program.
 * Pocas mazania stranky (~20-40 ms) procesor stoji, preto CAL SAVE ide
 * iba v rezime CALIB, ked sa nereguluje.
 */
#include <stddef.h>
#include <string.h>
#include "calib.h"
#include "sensors.h"
#include "fsm.h"
#include "comm_hooks.h"     /* kontrola parametrov funkcii volanych z comm.c */

#define CALIB_FLASH_ADDR    0x0800F800u
#define CALIB_MAGIC         0x314C4143u     /* "CAL1" */
#define CALIB_VERSION       1u
#define ADC_FULL_SCALE      4095.0f
#define CALIB_MIN_SPAN      100.0f          /* svetlo aspon o 100 bodov ADC nad tmou */
#define MIN_SPAN            1.0f            /* ochrana proti deleniu nulou */

typedef struct {
    uint32_t magic;
    uint32_t version;
    float    dark[SENSORS_NUM_CH];
    float    bright[SENSORS_NUM_CH];
    uint32_t check;                         /* FNV-1a z predchadzajucich bajtov */
} calib_record_t;

/* ---------- pristup k Flash ---------- */

#ifdef CALIB_HOST_TEST
#include "calib_host_hw.h"      /* nahrada Flash a prerusenia pre test na PC */
#else
#include "main.h"

extern uint32_t _sidata, _sdata, _edata;    /* z linker skriptu */

/* program aj inicializovane data musia koncit pred strankou kalibracie */
static bool hw_flash_free(void)
{
    uint32_t end = (uint32_t)&_sidata + ((uint32_t)&_edata - (uint32_t)&_sdata);
    return end <= CALIB_FLASH_ADDR;
}

static const calib_record_t *hw_flash_record(void)
{
    return (const calib_record_t *)CALIB_FLASH_ADDR;
}

static bool hw_flash_wait(void)
{
    while (FLASH->SR & FLASH_SR_BSY) {
    }
    bool ok = (FLASH->SR & (FLASH_SR_PGERR | FLASH_SR_WRPERR)) == 0u;
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPERR;   /* zapisom 1 sa mazu */
    return ok;
}

/* zmaze stranku a zapise zaznam po 16-bitovych slovach */
static bool hw_flash_write(const calib_record_t *rec)
{
    const uint16_t *src = (const uint16_t *)rec;
    volatile uint16_t *dst = (volatile uint16_t *)CALIB_FLASH_ADDR;
    bool ok;
    uint32_t i;

    if (FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR = FLASH_KEY1;
        FLASH->KEYR = FLASH_KEY2;
    }
    ok = hw_flash_wait();

    FLASH->CR |= FLASH_CR_PER;
    FLASH->AR  = CALIB_FLASH_ADDR;
    FLASH->CR |= FLASH_CR_STRT;
    ok = hw_flash_wait() && ok;
    FLASH->CR &= ~FLASH_CR_PER;

    FLASH->CR |= FLASH_CR_PG;
    for (i = 0; ok && i < sizeof(calib_record_t) / 2u; i++) {
        dst[i] = src[i];
        ok = hw_flash_wait();
    }
    FLASH->CR &= ~FLASH_CR_PG;
    FLASH->CR |= FLASH_CR_LOCK;
    return ok;
}

static inline uint32_t hw_irq_save(void)          { uint32_t p = __get_PRIMASK(); __disable_irq(); return p; }
static inline void     hw_irq_restore(uint32_t p) { __set_PRIMASK(p); }
#endif

/* ---------- stav ---------- */

static float dark[SENSORS_NUM_CH];          /* platne koeficienty, cita ich prerusenie DMA */
static float bright[SENSORS_NUM_CH];
static float new_dark[SENSORS_NUM_CH];      /* namerane, cakaju na CAL SAVE */
static float new_bright[SENSORS_NUM_CH];
static bool  have_dark, have_bright;
static bool  loaded;

static uint32_t record_check(const calib_record_t *rec)
{
    const uint8_t *p = (const uint8_t *)rec;
    uint32_t h = 2166136261u;
    uint32_t i;

    for (i = 0; i < offsetof(calib_record_t, check); i++) {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

static bool span_ok(const float *d, const float *b)
{
    uint32_t i;

    for (i = 0; i < SENSORS_NUM_CH; i++) {
        if (!(d[i] >= 0.0f) || !(b[i] <= ADC_FULL_SCALE) || !(b[i] - d[i] >= CALIB_MIN_SPAN)) {
            return false;
        }
    }
    return true;
}

static void set_active(const float *d, const float *b)
{
    uint32_t i;
    uint32_t p = hw_irq_save();

    for (i = 0; i < SENSORS_NUM_CH; i++) {
        dark[i]   = d[i];
        bright[i] = b[i];
    }
    hw_irq_restore(p);
}

/* aktualne surove hodnoty (priemer za 20 ms), false ak este nie su data */
static bool read_now(float out[SENSORS_NUM_CH])
{
    sensors_data_t d;
    uint32_t i;

    sensors_get(&d);
    if (d.seq == 0u) {
        return false;
    }
    for (i = 0; i < SENSORS_NUM_CH; i++) {
        out[i] = d.raw[i];
    }
    return true;
}

/* ---------- verejne funkcie ---------- */

void calib_init(void)
{
    static const float def_dark[SENSORS_NUM_CH]   = { 0.0f, 0.0f, 0.0f, 0.0f };
    static const float def_bright[SENSORS_NUM_CH] = { ADC_FULL_SCALE, ADC_FULL_SCALE,
                                                      ADC_FULL_SCALE, ADC_FULL_SCALE };
    const calib_record_t *rec;

    have_dark   = false;
    have_bright = false;
    loaded      = false;
    set_active(def_dark, def_bright);

    if (!hw_flash_free()) {
        return;
    }
    rec = hw_flash_record();
    if (rec->magic == CALIB_MAGIC && rec->version == CALIB_VERSION
        && rec->check == record_check(rec) && span_ok(rec->dark, rec->bright)) {
        set_active(rec->dark, rec->bright);
        loaded = true;
    }
}

float calib_normalize(uint8_t ch, float raw)
{
    float span, x;

    if (ch >= SENSORS_NUM_CH) {
        return 0.0f;
    }
    span = bright[ch] - dark[ch];
    if (span < MIN_SPAN) {
        span = MIN_SPAN;
    }
    x = (raw - dark[ch]) / span;

    /* zhora neorezavame: ked je svetlo silnejsie ako pri kalibracii,
     * orezanie na 1 by vyrovnalo vsetky kanaly a e by kleslo na 0 */
    if (x < 0.0f) {
        x = 0.0f;
    }
    return x;
}

bool calib_capture_dark(void)
{
    if (fsm_get_mode() != MODE_CALIB || !read_now(new_dark)) {
        return false;
    }
    have_dark = true;
    return true;
}

bool calib_capture_bright(void)
{
    float b[SENSORS_NUM_CH];
    uint32_t i;

    if (fsm_get_mode() != MODE_CALIB || !read_now(b)) {
        return false;
    }
    /* porovnat s novou tmou, ak uz je namerana, inak s platnou */
    if (!span_ok(have_dark ? new_dark : dark, b)) {
        return false;
    }
    for (i = 0; i < SENSORS_NUM_CH; i++) {
        new_bright[i] = b[i];
    }
    have_bright = true;
    return true;
}

bool calib_save(void)
{
    calib_record_t rec;
    const calib_record_t *stored;
    uint32_t i;

    if (fsm_get_mode() != MODE_CALIB || !have_dark || !have_bright
        || !span_ok(new_dark, new_bright) || !hw_flash_free()) {
        return false;
    }

    memset(&rec, 0, sizeof rec);
    rec.magic   = CALIB_MAGIC;
    rec.version = CALIB_VERSION;
    for (i = 0; i < SENSORS_NUM_CH; i++) {
        rec.dark[i]   = new_dark[i];
        rec.bright[i] = new_bright[i];
    }
    rec.check = record_check(&rec);

    if (!hw_flash_write(&rec)) {
        return false;
    }
    stored = hw_flash_record();
    if (memcmp(stored, &rec, sizeof rec) != 0) {
        return false;
    }

    set_active(new_dark, new_bright);
    loaded      = true;
    have_dark   = false;
    have_bright = false;
    return true;
}

bool calib_from_flash(void)
{
    return loaded;
}
