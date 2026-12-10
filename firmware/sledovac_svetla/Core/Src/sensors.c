/*
 * sensors.c
 * Snimace: ADC1 so 4 kanalmi, spustanie TIM2 (1 kHz), DMA
 * Zodpoveda: Kiraly
 *
 * TIM2 kazdu 1 ms spusti sekvenciu 4 kanalov, DMA uklada vysledky kruhovo
 * do adc_buf. Buffer ma dve polovice po 20 sekvenciach (20 ms).
 * Prerusenie v polovici (HT) spracuje prvu polovicu, prerusenie na konci (TC)
 * druhu. Kym sa jedna polovica spracuva, DMA zapisuje do druhej.
 */
#include "main.h"
#include "sensors.h"
#include "filter.h"
#include "calib.h"
#include "comm_hooks.h"     /* kontrola parametrov funkcii volanych z comm.c */

#define BLOCK_WORDS   (SENSORS_BLOCK_LEN * SENSORS_NUM_CH)   /* 80 hodnot = 20 ms */
#define BUF_WORDS     (2u * BLOCK_WORDS)

static volatile uint16_t adc_buf[BUF_WORDS];

static sensors_data_t sens_data;          /* zapisuje iba prerusenie DMA */
static ema_t          ema[SENSORS_NUM_CH];
static float          s_lost  = SENSORS_S_LOST_DEFAULT;
static float          s_found = SENSORS_S_FOUND_DEFAULT;
static volatile uint32_t err_count;

/* zaznam surovych dat */
typedef enum { RAW_IDLE = 0, RAW_RUNNING, RAW_DONE } raw_state_t;

static uint16_t             raw_cap[SENSORS_RAW_MAX][SENSORS_NUM_CH];
static volatile uint16_t    raw_n;          /* pozadovany pocet vzoriek */
static volatile uint16_t    raw_pos;        /* pocet ulozenych vzoriek */
static volatile raw_state_t raw_state = RAW_IDLE;

static void dma_start(void)
{
    LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_1);
    LL_DMA_ConfigAddresses(DMA1, LL_DMA_CHANNEL_1,
                           LL_ADC_DMA_GetRegAddr(ADC1, LL_ADC_DMA_REG_REGULAR_DATA),
                           (uint32_t)(uintptr_t)adc_buf,
                           LL_DMA_DIRECTION_PERIPH_TO_MEMORY);
    LL_DMA_SetDataLength(DMA1, LL_DMA_CHANNEL_1, BUF_WORDS);
    LL_DMA_ClearFlag_GI1(DMA1);
    LL_DMA_EnableIT_HT(DMA1, LL_DMA_CHANNEL_1);
    LL_DMA_EnableIT_TC(DMA1, LL_DMA_CHANNEL_1);
    LL_DMA_EnableIT_TE(DMA1, LL_DMA_CHANNEL_1);
    LL_DMA_EnableChannel(DMA1, LL_DMA_CHANNEL_1);
}

/* po chybe: zastavi ADC, nastavi DMA od zaciatku buffra a znova spusti,
 * aby poradie kanalov v buffri sedelo */
static void restart(void)
{
    if (LL_ADC_REG_IsConversionOngoing(ADC1)) {
        LL_ADC_REG_StopConversion(ADC1);
        while (LL_ADC_REG_IsStopConversionOngoing(ADC1)) {
        }
    }
    LL_ADC_ClearFlag_OVR(ADC1);
    dma_start();
    LL_ADC_REG_StartConversion(ADC1);
    err_count++;

    /* data musia ist za sebou bez medzery, zber zacne odznova */
    if (raw_state == RAW_RUNNING) {
        raw_pos = 0;
    }
}

void sensors_init(void)
{
    uint32_t i;

    for (i = 0; i < SENSORS_NUM_CH; i++) {
        filter_ema_reset(&ema[i]);
    }
    sens_data.lost = true;
    sens_data.seq  = 0;

    dma_start();

    /* kalibracia ADC, ADC musi byt vypnute (regulator zapina MX_ADC1_Init) */
    LL_ADC_StartCalibration(ADC1, LL_ADC_SINGLE_ENDED);
    while (LL_ADC_IsCalibrationOnGoing(ADC1)) {
    }
    /* medzi koncom kalibracie a zapnutim treba aspon 4 takty ADC */
    for (volatile uint32_t d = 0; d < 32u; d++) {
    }

    LL_ADC_Enable(ADC1);
    while (!LL_ADC_IsActiveFlag_ADRDY(ADC1)) {
        if (!LL_ADC_IsEnabled(ADC1)) {
            LL_ADC_Enable(ADC1);
        }
    }
    LL_ADC_ClearFlag_OVR(ADC1);

    /* pri externom spustani ADC iba caka na TRGO z TIM2 */
    LL_ADC_REG_StartConversion(ADC1);

    LL_TIM_SetCounter(TIM2, 0);
    LL_TIM_EnableCounter(TIM2);
}

/* spracuje jeden 20 ms blok: priemer, kalibracia, EMA, S, e_h, e_v, lost */
static void process_block(const volatile uint16_t *blk)
{
    float raw[SENSORS_NUM_CH];
    float y[SENSORS_NUM_CH];
    float S, e_h, e_v;
    bool  lost;
    uint32_t i;

    for (i = 0; i < SENSORS_NUM_CH; i++) {
        raw[i] = filter_mean_u16(blk + i, SENSORS_BLOCK_LEN, SENSORS_NUM_CH);
        y[i]   = filter_ema_step(&ema[i], calib_normalize((uint8_t)i, raw[i]));
    }

    S = y[SENSORS_CH_LH] + y[SENSORS_CH_PH] + y[SENSORS_CH_LD] + y[SENSORS_CH_PD];

    /* hystereza, aby priznak neblikal na hranici prahu */
    if (sens_data.lost) {
        lost = !(S > s_found);
    } else {
        lost = (S < s_lost);
    }

    if (lost || S < 1e-6f) {
        e_h = 0.0f;
        e_v = 0.0f;
    } else {
        e_h = ((y[SENSORS_CH_LH] + y[SENSORS_CH_LD]) - (y[SENSORS_CH_PH] + y[SENSORS_CH_PD])) / S;
        e_v = ((y[SENSORS_CH_LH] + y[SENSORS_CH_PH]) - (y[SENSORS_CH_LD] + y[SENSORS_CH_PD])) / S;
    }

    for (i = 0; i < SENSORS_NUM_CH; i++) {
        sens_data.raw[i] = raw[i];
        sens_data.ch[i]  = y[i];
    }
    sens_data.S    = S;
    sens_data.e_h  = e_h;
    sens_data.e_v  = e_v;
    sens_data.lost = lost;
    sens_data.seq++;
}

/* skopiruje vzorky z bloku do zaznamu, ak bezi zber */
static void raw_store(const volatile uint16_t *blk)
{
    uint32_t k, c;

    if (raw_state != RAW_RUNNING) {
        return;
    }
    for (k = 0; k < SENSORS_BLOCK_LEN && raw_pos < raw_n; k++) {
        for (c = 0; c < SENSORS_NUM_CH; c++) {
            raw_cap[raw_pos][c] = blk[k * SENSORS_NUM_CH + c];
        }
        raw_pos++;
    }
    if (raw_pos >= raw_n) {
        raw_state = RAW_DONE;
    }
}

void sensors_dma_irq(void)
{
    if (LL_DMA_IsActiveFlag_TE1(DMA1) || LL_ADC_IsActiveFlag_OVR(ADC1)) {
        /* chyba prenosu vypne kanal DMA, pretecenie ADC moze posunut kanaly */
        restart();
        return;
    }
    if (LL_DMA_IsActiveFlag_HT1(DMA1)) {
        LL_DMA_ClearFlag_HT1(DMA1);
        raw_store(&adc_buf[0]);
        process_block(&adc_buf[0]);
    }
    if (LL_DMA_IsActiveFlag_TC1(DMA1)) {
        LL_DMA_ClearFlag_TC1(DMA1);
        raw_store(&adc_buf[BLOCK_WORDS]);
        process_block(&adc_buf[BLOCK_WORDS]);
    }
}

void sensors_get(sensors_data_t *out)
{
    /* kopirovanie nesmie prerusit DMA, inak by boli hodnoty z dvoch blokov */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = sens_data;
    __set_PRIMASK(primask);
}

bool sensors_set_lost_thresholds(float lost, float found)
{
    if (!(lost >= 0.0f) || !(found > lost) || found > 4.0f) {
        return false;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_lost  = lost;
    s_found = found;
    __set_PRIMASK(primask);
    return true;
}

uint32_t sensors_error_count(void)
{
    return err_count;
}

bool sensors_raw_capture(uint16_t n)
{
    if (n == 0u || n > SENSORS_RAW_MAX) {
        return false;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    raw_n     = n;
    raw_pos   = 0;
    raw_state = RAW_RUNNING;
    __set_PRIMASK(primask);
    return true;
}

bool sensors_raw_ready(void)
{
    return raw_state == RAW_DONE;
}

bool sensors_raw_get(uint16_t i, uint16_t out[4])
{
    uint32_t c;

    if (raw_state != RAW_DONE || i >= raw_n) {
        return false;
    }
    for (c = 0; c < SENSORS_NUM_CH; c++) {
        out[c] = raw_cap[i][c];
    }
    return true;
}
