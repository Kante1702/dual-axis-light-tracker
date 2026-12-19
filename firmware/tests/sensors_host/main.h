/*
 * sensors_host/main.h
 * Nahrada main.h (LL ADC, DMA, TIM2, prerusenia) pre test sensors.c na PC.
 * Priecinok sa dava do -I pred Core/Inc, aby sa pouzil namiesto skutocneho main.h.
 */
#ifndef HOST_MAIN_H
#define HOST_MAIN_H
#include <stdint.h>
#include <stdbool.h>
#define LL_DMA_CHANNEL_1 1
#define LL_DMA_DIRECTION_PERIPH_TO_MEMORY 0
#define LL_ADC_DMA_REG_REGULAR_DATA 0
#define LL_ADC_SINGLE_ENDED 0
#define DMA1 0
#define ADC1 0
#define TIM2 0
extern int f_ht, f_tc, f_te, f_ovr, n_restart;
static inline void LL_DMA_DisableChannel(int a,int b){(void)a;(void)b;}
static inline void LL_DMA_EnableChannel(int a,int b){(void)a;(void)b;}
static inline void LL_DMA_ConfigAddresses(int a,int b,uint32_t c,uint32_t d,int e){(void)a;(void)b;(void)c;(void)d;(void)e;}
static inline uint32_t LL_ADC_DMA_GetRegAddr(int a,int b){(void)a;(void)b;return 0;}
static inline void LL_DMA_SetDataLength(int a,int b,int c){(void)a;(void)b;(void)c;}
static inline void LL_DMA_ClearFlag_GI1(int a){(void)a;f_ht=f_tc=f_te=0;}
static inline void LL_DMA_EnableIT_HT(int a,int b){(void)a;(void)b;}
static inline void LL_DMA_EnableIT_TC(int a,int b){(void)a;(void)b;}
static inline void LL_DMA_EnableIT_TE(int a,int b){(void)a;(void)b;}
static inline int LL_ADC_REG_IsConversionOngoing(int a){(void)a;return 1;}
static inline void LL_ADC_REG_StopConversion(int a){(void)a;n_restart++;}
static inline int LL_ADC_REG_IsStopConversionOngoing(int a){(void)a;return 0;}
static inline void LL_ADC_ClearFlag_OVR(int a){(void)a;f_ovr=0;}
static inline void LL_ADC_REG_StartConversion(int a){(void)a;}
static inline void LL_ADC_StartCalibration(int a,int b){(void)a;(void)b;}
static inline int LL_ADC_IsCalibrationOnGoing(int a){(void)a;return 0;}
static inline void LL_ADC_Enable(int a){(void)a;}
static inline int LL_ADC_IsEnabled(int a){(void)a;return 1;}
static inline int LL_ADC_IsActiveFlag_ADRDY(int a){(void)a;return 1;}
static inline int LL_ADC_IsActiveFlag_OVR(int a){(void)a;return f_ovr;}
static inline int LL_DMA_IsActiveFlag_TE1(int a){(void)a;return f_te;}
static inline int LL_DMA_IsActiveFlag_HT1(int a){(void)a;return f_ht;}
static inline int LL_DMA_IsActiveFlag_TC1(int a){(void)a;return f_tc;}
static inline void LL_DMA_ClearFlag_HT1(int a){(void)a;f_ht=0;}
static inline void LL_DMA_ClearFlag_TC1(int a){(void)a;f_tc=0;}
static inline void LL_TIM_SetCounter(int a,int b){(void)a;(void)b;}
static inline void LL_TIM_EnableCounter(int a){(void)a;}
static inline uint32_t __get_PRIMASK(void){return 0;}
static inline void __disable_irq(void){}
static inline void __set_PRIMASK(uint32_t p){(void)p;}
#endif
