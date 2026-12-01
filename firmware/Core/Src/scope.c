/*
 * scope.c - one-channel USB oscilloscope for the STM32F407G-DISC1
 * See scope.h for the protocol. Peripherals used: ADC1, ADC2, ADC3,
 * DMA2 Stream0, TIM2, PA1. Everything here is set up by registers, so
 * nothing for these peripherals needs to be enabled in CubeMX.
 */
#include "scope.h"
#include "main.h"
#include "usbd_cdc_if.h"
#include "usbd_cdc.h"
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

#define SCOPE_MAX_N      16384u
#define HDR_BYTES        12u
#define VREFINT_CAL      (*(const uint16_t *)0x1FFF7A2AUL) /* raw VREFINT at 3.3 V, 30 C */
#define ADC_CLK_MAX      36000000u                        /* datasheet limit */

/* header + samples in one buffer, so one USB transfer sends a whole frame */
static uint32_t frame32[(HDR_BYTES + 2u * SCOPE_MAX_N) / 4u];
static uint8_t  *const frame   = (uint8_t *)frame32;
static uint16_t *const samples = (uint16_t *)((uint8_t *)frame32 + HDR_BYTES);

static volatile uint8_t  req_pending;
static volatile uint32_t req_rate;
static volatile uint16_t req_n;

static uint32_t adc_clk, tim_clk, vdda_mv = 3000;

/* ADCPRE /2 /4 /6 /8 -> smallest divider that keeps ADCCLK <= 36 MHz */
static void pick_adc_clock(void)
{
    uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();
    uint32_t pre = 0;
    while (pre < 3u && pclk2 / (2u * (pre + 1u)) > ADC_CLK_MAX) pre++;
    adc_clk = pclk2 / (2u * (pre + 1u));
    ADC123_COMMON->CCR = (ADC123_COMMON->CCR & ~ADC_CCR_ADCPRE) | (pre << ADC_CCR_ADCPRE_Pos);

    /* TIM2 sits on APB1; its clock is doubled when the APB1 prescaler is not 1 */
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    tim_clk = ((RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos) >= 4u ? 2u * pclk1 : pclk1;
}

static void short_delay(void)
{
    for (volatile uint32_t i = 0; i < 2000u; i++) { }
}

static void adcs_off(void)
{
    TIM2->CR1 = 0;
    ADC1->CR2 = 0; ADC2->CR2 = 0; ADC3->CR2 = 0;
    ADC123_COMMON->CCR &= ~(ADC_CCR_MULTI | ADC_CCR_DMA | ADC_CCR_DDS | ADC_CCR_DELAY);
    DMA2_Stream0->CR &= ~DMA_SxCR_EN;
    while (DMA2_Stream0->CR & DMA_SxCR_EN) { }
    DMA2->LIFCR = 0x3Du;                        /* clear all stream 0 flags */
}

/* the board's 3 V supply is the ADC reference, so measure it once */
static void measure_vdda(void)
{
    adcs_off();
    ADC123_COMMON->CCR |= ADC_CCR_TSVREFE;
    ADC1->CR1 = 0;
    ADC1->SQR1 = 0;
    ADC1->SQR3 = 17u;                           /* VREFINT */
    ADC1->SMPR1 = 7u << ADC_SMPR1_SMP17_Pos;    /* 480 cycles */
    ADC1->CR2 = ADC_CR2_ADON;
    for (volatile uint32_t i = 0; i < 20000u; i++) { } /* VREFINT start-up, >10 us */

    uint32_t sum = 0;
    for (int k = 0; k < 32; k++) {
        ADC1->SR = 0;
        ADC1->CR2 |= ADC_CR2_SWSTART;
        while (!(ADC1->SR & ADC_SR_EOC)) { }
        sum += ADC1->DR;
    }
    ADC1->CR2 = 0;
    ADC123_COMMON->CCR &= ~ADC_CCR_TSVREFE;

    uint32_t avg = sum / 32u;
    if (avg > 0u) vdda_mv = 3300u * VREFINT_CAL / avg;
    if (vdda_mv < 2400u || vdda_mv > 3600u) vdda_mv = 3000u; /* not plausible: assume 3.0 V */
}

void scope_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_DMA2EN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN | RCC_APB2ENR_ADC2EN | RCC_APB2ENR_ADC3EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;

    GPIOA->MODER |= 3u << (1u * 2u);            /* PA1 analog */
    GPIOA->PUPDR &= ~(3u << (1u * 2u));

    pick_adc_clock();
    measure_vdda();
}

void scope_on_rx(const uint8_t *buf, uint32_t len)
{
    if (len < 12u || buf[0] != 'S' || buf[1] != 'C') return;
    uint32_t rate; uint16_t n;
    memcpy(&rate, buf + 4, 4);
    memcpy(&n, buf + 8, 2);
    req_rate = rate;
    req_n = n;
    req_pending = 1;
}

static void dma_start(volatile uint32_t *src, uint32_t count, uint32_t size_bits)
{
    DMA2_Stream0->PAR  = (uint32_t)src;
    DMA2_Stream0->M0AR = (uint32_t)samples;
    DMA2_Stream0->NDTR = count;
    DMA2_Stream0->FCR  = 0;                     /* direct mode */
    DMA2_Stream0->CR   = (0u << DMA_SxCR_CHSEL_Pos)   /* channel 0 = ADC1 */
                       | (2u << DMA_SxCR_PL_Pos)      /* high priority */
                       | (size_bits << DMA_SxCR_MSIZE_Pos)
                       | (size_bits << DMA_SxCR_PSIZE_Pos)
                       | DMA_SxCR_MINC;               /* peripheral -> memory */
    DMA2_Stream0->CR  |= DMA_SxCR_EN;
}

static int dma_wait(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    while (!(DMA2->LISR & DMA_LISR_TCIF0)) {
        if ((DMA2->LISR & DMA_LISR_TEIF0) || HAL_GetTick() - t0 > timeout_ms) return 0;
    }
    return 1;
}

/* sampling time code: the longest one that still fits the sample period */
static uint32_t pick_smp(uint32_t cycles_per_sample)
{
    static const uint16_t smp[8] = {3, 15, 28, 56, 84, 112, 144, 480};
    uint32_t code = 0;
    for (uint32_t i = 0; i < 8u; i++)
        if (smp[i] + 12u <= cycles_per_sample) code = i;
    return code;
}

/* mode 0: ADC1 alone, started by TIM2 at tim_clk / div */
static uint32_t capture_single(uint32_t rate, uint32_t n)
{
    uint32_t single_max = adc_clk / 15u;
    uint32_t min_div = (tim_clk + single_max - 1u) / single_max;
    uint32_t div = (tim_clk + rate / 2u) / (rate ? rate : 1u);
    if (div < min_div) div = min_div;
    uint32_t real_rate = tim_clk / div;

    adcs_off();
    ADC1->CR1 = 0;
    ADC1->SQR1 = 0;
    ADC1->SQR3 = 1u;                            /* PA1 */
    uint32_t cycles = (uint32_t)(((uint64_t)adc_clk * div) / tim_clk);
    ADC1->SMPR2 = pick_smp(cycles) << ADC_SMPR2_SMP1_Pos;
    ADC1->CR2 = ADC_CR2_ADON;
    short_delay();
    ADC1->SR = 0;

    TIM2->PSC = 0;
    TIM2->ARR = div - 1u;
    TIM2->CNT = 0;
    TIM2->CR2 = 2u << TIM_CR2_MMS_Pos;          /* TRGO on update */
    TIM2->EGR = TIM_EGR_UG;

    dma_start(&ADC1->DR, n, 1u);                /* 16-bit */
    ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_DMA
              | (1u << ADC_CR2_EXTEN_Pos)       /* rising edge */
              | (6u << ADC_CR2_EXTSEL_Pos);     /* TIM2_TRGO */
    TIM2->CR1 = TIM_CR1_CEN;

    uint32_t ms = (uint32_t)((uint64_t)n * 1000u / real_rate) + 200u;
    int ok = dma_wait(ms);
    adcs_off();
    return ok ? real_rate : 0u;
}

/* mode 1: ADC1, ADC2, ADC3 take turns on PA1, 5 ADC clocks apart */
static uint32_t capture_triple(uint32_t n)
{
    adcs_off();
    ADC_TypeDef *a[3] = {ADC1, ADC2, ADC3};
    for (int i = 0; i < 3; i++) {
        a[i]->CR1 = 0;
        a[i]->SQR1 = 0;
        a[i]->SQR3 = 1u;
        a[i]->SMPR2 = 0;                        /* 3 cycles */
    }
    ADC123_COMMON->CCR = (ADC123_COMMON->CCR & ADC_CCR_ADCPRE)
                       | (0x17u << ADC_CCR_MULTI_Pos)   /* triple interleaved */
                       | (0u << ADC_CCR_DELAY_Pos)      /* 5 cycles */
                       | (2u << ADC_CCR_DMA_Pos);       /* DMA mode 2: two samples per word */
    for (int i = 0; i < 3; i++) a[i]->CR2 = ADC_CR2_ADON | ADC_CR2_CONT;
    short_delay();
    ADC1->SR = 0; ADC2->SR = 0; ADC3->SR = 0;

    dma_start(&ADC123_COMMON->CDR, n / 2u, 2u);  /* 32-bit */
    ADC1->CR2 |= ADC_CR2_SWSTART;

    int ok = dma_wait(200u);
    adcs_off();
    return ok ? adc_clk / 5u : 0u;
}

void scope_poll(void)
{
    if (!req_pending) return;

    USBD_CDC_HandleTypeDef *cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (cdc == NULL || cdc->TxState != 0u) return;  /* last frame still going out */

    uint32_t rate = req_rate;
    uint32_t n = req_n;
    req_pending = 0;

    if (n < 64u) n = 64u;
    if (n > SCOPE_MAX_N) n = SCOPE_MAX_N;
    n &= ~1u;

    uint32_t single_max = adc_clk / 15u;
    uint8_t mode = (rate > single_max + single_max / 5u) ? 1u : 0u;
    uint32_t real = mode ? capture_triple(n) : capture_single(rate, n);
    if (real == 0u) { memset(samples, 0, 2u * n); real = rate; }

    frame[0] = 'S'; frame[1] = 'D'; frame[2] = mode; frame[3] = 0;
    memcpy(frame + 4, &real, 4);
    uint16_t v = (uint16_t)vdda_mv, nn = (uint16_t)n;
    memcpy(frame + 8, &v, 2);
    memcpy(frame + 10, &nn, 2);

    uint32_t t0 = HAL_GetTick();
    while (CDC_Transmit_FS(frame, (uint16_t)(HDR_BYTES + 2u * n)) == USBD_BUSY) {
        if (HAL_GetTick() - t0 > 100u) break;
    }
}
