/*
 * ina219.h
 * INA219 cez I2C1: napatie, prud, vykon a energia panelu
 *
 * Zapojenie: panel+ -> VIN+, VIN- -> zataz -> panel- = GND.
 * Bocnik 0,1 ohm, rozsah +-40 mV, teda do 400 mA.
 */
#ifndef INA219_H
#define INA219_H

#include <stdint.h>
#include <stdbool.h>

#define INA219_ADDR      0x40u      /* A0 = A1 = GND */

typedef struct {
    float u_v;      /* napatie panelu (zbernica + bocnik) [V] */
    float i_ma;     /* prud po EMA filtri [mA] */
    float p_mw;     /* vykon panelu [mW] */
    float e_j;      /* energia od posledneho vynulovania [J] */
    bool  ok;       /* modul odpoveda */
} ina219_data_t;

bool     ina219_init(void);                         /* false = modul neodpoveda */
void     ina219_update(float dt_s, bool integrate); /* raz za tick */
void     ina219_get(ina219_data_t *out);
bool     ina219_reset_energy(void);                 /* prikaz PV RESET */
uint32_t ina219_error_count(void);

#endif /* INA219_H */
