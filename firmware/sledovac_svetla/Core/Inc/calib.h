/*
 * calib.h
 * Kalibracia snimacov (tma / referencne svetlo), ulozenie do Flash
 * Zodpoveda: Kiraly
 *
 * Postup cez UART v rezime CALIB:
 *   CAL DARK     snimace zakryte, ulozi aktualne hodnoty ako tmu
 *   CAL BRIGHT   referencne svetlo, ulozi aktualne hodnoty ako svetlo
 *   CAL SAVE     zapise obe do Flash, nove hodnoty hned platia
 * Po starte sa kalibracia nacita z Flash. Ak tam nie je, plati
 * tma = 0 a svetlo = 4095.
 */
#ifndef CALIB_H
#define CALIB_H

#include <stdint.h>
#include <stdbool.h>

void  calib_init(void);     /* nacita kalibraciu z Flash, volat pred sensors_init */

/* hodnota ADC -> 0..1 podla kalibracie, pod tmou 0, nad referenciou moze byt > 1 */
float calib_normalize(uint8_t ch, float raw);

/* prikazy CAL DARK | BRIGHT | SAVE, false = #ERR BUSY
 * DARK/BRIGHT: false mimo rezimu CALIB, kym nie su data zo snimacov,
 *              pri BRIGHT aj vtedy, ked je svetlo takmer rovnake ako tma
 * SAVE:        false mimo CALIB, ak chyba DARK alebo BRIGHT, alebo zapis zlyha */
bool  calib_capture_dark(void);
bool  calib_capture_bright(void);
bool  calib_save(void);

bool  calib_from_flash(void);   /* true = plati kalibracia z Flash, false = predvolena */

#endif /* CALIB_H */
