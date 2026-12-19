/*
 * sensors.h
 * Snimace: ADC1 so 4 kanalmi, spustanie TIM2 (1 kHz), DMA
 * Zodpoveda: Kiraly
 *
 * Kazdych 20 ms (blok 20 vzoriek na kanal) sa spocita priemer, kalibracia,
 * EMA filter, sucet S, odchylky e_h, e_v a priznak straty zdroja.
 * Vysledok sa cita cez sensors_get().
 *
 * Snimace pri pohlade spredu (zo strany lampy):
 *    LH | PH
 *   ----+----
 *    LD | PD
 */
#ifndef SENSORS_H
#define SENSORS_H

#include <stdint.h>
#include <stdbool.h>

/* poradie kanalov = poradie v sekvencii ADC (CubeMX rank 1..4) */
#define SENSORS_CH_LH       0u      /* PA0, ADC1_IN1  */
#define SENSORS_CH_PH       1u      /* PA1, ADC1_IN2  */
#define SENSORS_CH_LD       2u      /* PA3, ADC1_IN4  */
#define SENSORS_CH_PD       3u      /* PB0, ADC1_IN11 */
#define SENSORS_NUM_CH      4u

#define SENSORS_BLOCK_LEN   20u     /* vzoriek na kanal v bloku, pri 1 kHz = 20 ms */

#define SENSORS_S_LOST_DEFAULT   0.3f   /* S pod touto hodnotou = zdroj strateny */
#define SENSORS_S_FOUND_DEFAULT  0.5f   /* S nad touto hodnotou = zdroj znova najdeny */

typedef struct {
    float    raw[SENSORS_NUM_CH];   /* priemer za 20 ms v jednotkach ADC, 0..4095 */
    float    ch[SENSORS_NUM_CH];    /* kalibrovane a vyfiltrovane, nominalne 0..1 */
    float    S;                     /* sucet ch[], nominalne 0..4 */
    float    e_h;                   /* -1..1, > 0 = zdroj vlavo (strana LH/LD) */
    float    e_v;                   /* -1..1, > 0 = zdroj hore (strana LH/PH) */
    bool     lost;                  /* zdroj strateny (hystereza), vtedy e_h = e_v = 0 */
    uint32_t seq;                   /* +1 pri kazdom novom 20 ms bloku, 0 = este ziadne data */
} sensors_data_t;

/* volat po MX_DMA_Init, MX_ADC1_Init, MX_TIM2_Init a po calib_init, filter_init */
void sensors_init(void);

/* volat z DMA1_Channel1_IRQHandler */
void sensors_dma_irq(void);

/* kopia poslednych hodnot, da sa volat z hlavnej slucky aj z prerusenia */
void sensors_get(sensors_data_t *out);

/* prahy S pre stratu zdroja, musi platit 0 <= lost < found */
bool sensors_set_lost_thresholds(float lost, float found);

/* pocet chyb ADC/DMA (pretecenie, chyba prenosu), po kazdej sa meranie restartuje */
uint32_t sensors_error_count(void);

/* ---------- zaznam surovych dat do RAM (prikaz RAW <n>) ----------
 * Surove hodnoty ADC pri 1 kHz bez kalibracie a filtra, na meranie sumu.
 * Zber zacne pri najblizsom 20 ms bloku a trva n ms. Novy RAW pocas zberu
 * ho zacne odznova. */
#define SENSORS_RAW_MAX     500u    /* 500 vzoriek * 4 kanaly * 2 B = 4 kB RAM */

bool sensors_raw_capture(uint16_t n);              /* spusti zber, 1..SENSORS_RAW_MAX */
bool sensors_raw_ready(void);                      /* true = zber hotovy, data sa daju citat */
bool sensors_raw_get(uint16_t i, uint16_t out[4]); /* vzorka i: LH, PH, LD, PD; false ak i >= n */

#endif /* SENSORS_H */
