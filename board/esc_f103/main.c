/*
 * Two-motor ESC firmware for the gen-1 hoverboard main board (GD32F103RCT6 / STM32F103RCT6).
 * Hardware set-up like EFeru hoverboard-firmware-hack-FOC (Src/setup.c, BOARD_VARIANT 0), written
 * with registers; the motor control of each wheel is motor.c (compiled twice).
 * Driven from the ST-Link monitor only: esc_monitor.py --f103 (left dbg 0x20000004, right 0x20000100).
 */
#include <stdint.h>
#include "regs.h"
#include "esc_config.h"
#include "board.h"
#include "esc.h"

volatile uint32_t ms_tick;
uint8_t crash_boot;
static volatile uint32_t adc_buf[5];           /* low half ADC1, high half ADC2 (dual simultaneous) */
static volatile uint16_t temp_raw;
static volatile uint32_t isr_cnt;

void SysTick_Handler(void) { ms_tick++; }

void motors_off(void) { TIM1->BDTR &= ~(1u << 15); TIM8->BDTR &= ~(1u << 15); }

/* ADC sequence, one per PWM period, triggered by TIM8 (EFeru):
 *          ADC1                    ADC2
 *   [0]  PC1  right DC current   PC0  left DC current
 *   [1]  PA0  left phase A       PC3  left phase B
 *   [2]  PC4  right phase B      PC5  right phase C
 *   [3]  PC2  battery            PC0  (repeat; PA2 is USART2 TX)
 *   [4]  temperature sensor      PC0  (repeat; PA3 is USART2 RX)                                                   */
void DMA1_Channel1_IRQHandler(void) {
  DMA1_IFCR = 0x0Fu;
  isr_cnt++;
  uint32_t w0 = adc_buf[0], w1 = adc_buf[1], w2 = adc_buf[2], w3 = adc_buf[3], w4 = adc_buf[4];
  uint16_t bat = (uint16_t)(w3 & 0xFFFu);
  temp_raw = (uint16_t)(w4 & 0xFFFu);
  motor_isr0((uint16_t)(w1 & 0xFFFu), (uint16_t)((w0 >> 16) & 0xFFFu), bat);     /* left  */
  motor_isr1((uint16_t)(w2 & 0xFFFu), (uint16_t)(w0 & 0xFFFu), bat);             /* right */
}

/* =====================================================================
 *  Hardware init
 * ===================================================================== */
static void pin(GPIO_t *g, uint32_t n, uint32_t cfg) {
  volatile uint32_t *r = (n < 8) ? &g->CRL : &g->CRH;
  uint32_t sh = (n & 7u) * 4u;
  *r = (*r & ~(0xFu << sh)) | (cfg << sh);
}

static void clock_init(void) {
  FLASH_ACR = 0x12u;                                    /* prefetch + 2 wait states */
  /* PLL = HSI/2 * 16 = 64 MHz, APB1 /2, APB2 /1, ADC /4 = 16 MHz (EFeru) */
  RCC_CFGR = (0xEu << 18) | (1u << 14) | (4u << 8);
  RCC_CR |= (1u << 24);
  while (!(RCC_CR & (1u << 25))) { }
  RCC_CFGR = (RCC_CFGR & ~3u) | 2u;
  while (((RCC_CFGR >> 2) & 3u) != 2u) { }
}

static void gpio_init(void) {
  RCC_APB2ENR |= (1u << 0) | (1u << 2) | (1u << 3) | (1u << 4) | (1u << 5);   /* AFIO, GPIOA..D */
  RCC_AHBENR  |= 1u;                                                         /* DMA1 */

  /* power latch PA5 high first: the board stays on when the button is released */
  GPIOA->BSRR = (1u << 5);  pin(GPIOA, 5, GP_OUT);
  GPIOA->BRR  = (1u << 4);  pin(GPIOA, 4, GP_OUT);      /* buzzer off */
  GPIOB->BRR  = (1u << 2);  pin(GPIOB, 2, GP_OUT);      /* LED off */
  pin(GPIOA, 1, GP_IN_FLOAT);                           /* power button */

  /* halls: inputs without pull (pull-ups on the board), like EFeru */
  pin(GPIOB, 5, GP_IN_FLOAT); pin(GPIOB, 6, GP_IN_FLOAT); pin(GPIOB, 7, GP_IN_FLOAT);
  pin(GPIOC, 10, GP_IN_FLOAT); pin(GPIOC, 11, GP_IN_FLOAT); pin(GPIOC, 12, GP_IN_FLOAT);

  /* analog: PA0, PC0..PC5 */
  pin(GPIOA, 0, GP_IN_ANALOG);
  for (uint32_t n = 0; n <= 5; n++) pin(GPIOC, n, GP_IN_ANALOG);
}

static void tim_pwm(TIM_t *t) {
  t->CR1   = (1u << 5);                                 /* center aligned 1, no ARR preload (EFeru) */
  t->PSC   = 0;
  t->ARR   = PWM_ARR;
  t->RCR   = 0;
  t->CCMR1 = 0x6868u;                                   /* CH1, CH2 PWM1 + preload */
  t->CCMR2 = 0x0068u;                                   /* CH3 PWM1 + preload */
  t->CCR1 = t->CCR2 = t->CCR3 = PWM_ARR / 2;
  t->BDTR  = PWM_DEADTIME | (1u << 10) | (1u << 11);    /* OSSI, OSSR, MOE off */
  t->CCER  = 0x0DDDu;                                   /* CCxE, CCxNE, CCxNP: low side active low */
  t->EGR   = 1u;
}

static void tim_init(void) {
  RCC_APB2ENR |= (1u << 11) | (1u << 13);               /* TIM1, TIM8 */
  DBGMCU_CR |= (1u << 8) | (1u << 10) | (1u << 17);     /* core halted: IWDG frozen, TIM1 / TIM8 outputs off */

  tim_pwm(TIM1);                                        /* right, master: TRGO = counter enable */
  TIM1->CR2 = (1u << 4) | (1u << 9) | (1u << 11) | (1u << 13);
  tim_pwm(TIM8);                                        /* left, slave gated by TIM1; TRGO = update -> ADC */
  TIM8->CR2  = (2u << 4) | (1u << 9) | (1u << 11) | (1u << 13);
  TIM8->SMCR = (0u << 4) | 5u;                          /* TS = ITR0 (TIM1), SMS = gated */
  TIM8->CNT  = ADC_TOTAL_CONV_TIME;                     /* sample in the low-side window of both motors */
  TIM8->RCR  = 1;                                       /* one update (ADC trigger) per PWM period */
  TIM8->CR1 |= 1u;                                      /* counts once TIM1 runs */

  /* hand the pins to the timers: high sides PA8..10 / PC6..8, low sides PB13..15 / PA7 PB0 PB1 */
  pin(GPIOA, 8, GP_AF); pin(GPIOA, 9, GP_AF); pin(GPIOA, 10, GP_AF);
  pin(GPIOB, 13, GP_AF); pin(GPIOB, 14, GP_AF); pin(GPIOB, 15, GP_AF);
  pin(GPIOC, 6, GP_AF); pin(GPIOC, 7, GP_AF); pin(GPIOC, 8, GP_AF);
  pin(GPIOA, 7, GP_AF); pin(GPIOB, 0, GP_AF); pin(GPIOB, 1, GP_AF);

  TIM1->CR1 |= 1u;                                      /* both start together */
}

static void adc_cal(ADC_t *a) {
  a->CR2 |= 1u;                                         /* ADON */
  for (volatile int i = 0; i < 1000; i++) { }
  a->CR2 |= (1u << 3);                                  /* RSTCAL */
  for (int g = 0; (a->CR2 & (1u << 3)) && g < 100000; g++) { }
  a->CR2 |= (1u << 2);                                  /* CAL */
  for (int g = 0; (a->CR2 & (1u << 2)) && g < 100000; g++) { }
}

static void adc_init(void) {
  RCC_APB2ENR |= (1u << 9) | (1u << 10);                /* ADC1, ADC2 */
  AFIO_MAPR = (AFIO_MAPR & ~(7u << 24)) | (2u << 24) | (1u << 18);   /* keep SWD (JTAG off), ADC1 regular trigger = TIM8 TRGO */

  ADC1->CR1 = (1u << 8) | (6u << 16);                   /* SCAN, dual: regular simultaneous */
  ADC2->CR1 = (1u << 8);
  /* sample times: DC currents 1.5, phases / battery 7.5, temperature 239.5 (and its partner) */
  ADC1->SMPR1 = (0u << 3) | (1u << 6) | (1u << 12) | (7u << 18);         /* ch11, ch12, ch14, ch16 */
  ADC1->SMPR2 = (1u << 0);                                                /* ch0 */
  ADC2->SMPR1 = (0u << 0) | (1u << 9) | (1u << 15);                       /* ch10, ch13, ch15 */
  ADC2->SMPR2 = (1u << 6) | (1u << 9);                                    /* ch2, ch3 (as the stock firmware: 7.5) */
  ADC1->SQR1 = (4u << 20);  ADC2->SQR1 = (4u << 20);    /* 5 conversions */
  ADC1->SQR3 = 11u | (0u << 5) | (14u << 10) | (12u << 15) | (16u << 20);
  ADC2->SQR3 = 10u | (13u << 5) | (15u << 10) | (10u << 15) | (10u << 20);   /* PA2/PA3 = USART2: not sampled */
  ADC1->CR2 = (1u << 8) | (6u << 17) | (1u << 20) | (1u << 23);   /* DMA, EXTSEL = TIM8 TRGO (remapped), EXTTRIG, TSVREFE */
  ADC2->CR2 = (7u << 17) | (1u << 20);                            /* slave: SWSTART, EXTTRIG */
  adc_cal(ADC2);
  adc_cal(ADC1);
  /* every write of CR2 with ADON = 1 starts a conversion: let those stray sequences finish (the timers
     do not run yet, so no real trigger comes), then empty the data registers. Otherwise the DMA starts
     one word late and every reading lands in the wrong place (temperature in the battery slot ...) */
  for (volatile int i = 0; i < 20000; i++) { }
  (void)ADC1->DR; (void)ADC2->DR;
  ADC1->SR = 0; ADC2->SR = 0;

  DMA1_CCR1   = 0;
  DMA1_CNDTR1 = 5;
  DMA1_CPAR1  = (uint32_t)&ADC1->DR;
  DMA1_CMAR1  = (uint32_t)adc_buf;
  DMA1_CCR1   = (2u << 10) | (2u << 8) | (1u << 7) | (1u << 5) | (1u << 1);   /* 32 bit, MINC, CIRC, TCIE */
  DMA1_CCR1  |= 1u;
  nvic_enable(IRQ_DMA1_CH1, 0);
}

static void tim3_init(void) {                           /* 1 MHz time stamps (ISR time) */
  RCC_APB1ENR |= (1u << 1);
  TIM3->PSC = (SYSCLK_HZ / 1000000u) - 1u;              /* APB1 timer clock = 64 MHz */
  TIM3->ARR = 0xFFFFu;
  TIM3->EGR = 1u;
  TIM3->CR1 = 1u;
}

static void iwdg_init(void) {
  IWDG_KR  = 0xCCCCu;
  IWDG_KR  = 0x5555u;
  IWDG_PR  = 1u;                                        /* /8 -> ~5 kHz */
  IWDG_RLR = 500u;                                      /* ~100 ms */
  IWDG_KR  = 0xAAAAu;
}

/* MCU temperature: V25 = 1.43 V, 4.3 mV/degC (F1 has no factory calibration) */
static void temp_update(void) {
  static uint32_t last_ms;
  static int32_t filt = -1;
  if (ms_tick - last_ms < 100u) return;
  last_ms = ms_tick;
  int32_t raw = temp_raw;
  if (raw == 0) return;
  int32_t t10 = 250 + (1775 - raw) * 18736 / 10000;     /* 3300 mV / 4096 / 4.3 mV * 10 */
  filt = (filt < 0) ? (t10 << 4) : filt + (((t10 << 4) - filt) >> 3);
  motor_temp0((int16_t)(filt >> 4));
  motor_temp1((int16_t)(filt >> 4));
}

int main(void) {
  clock_init();
  gpio_init();
  motor_init0();
  motor_init1();
  adc_init();                                   /* before the timers: the first trigger starts a clean sequence */
  tim_init();
  tim3_init();
  link_init();                                  /* USART2 PA2/PA3 to the ESP */

  SCB_SHPR3 = (SCB_SHPR3 & 0x00FFFFFFu) | (0xF0u << 24);   /* SysTick lowest priority */
  SYST_RVR = SYSCLK_HZ / 1000u - 1u;
  SYST_CVR = 0;
  SYST_CSR = 7u;
  if (RCC_CSR & (1u << 27)) crash_rec.magic = 0;            /* power-on: RAM holds random data */
  RCC_CSR |= (1u << 24);                                    /* clear the reset flags */
  if (crash_rec.magic == CRASH_MAGIC && crash_rec.check == ~crash_rec.pc) {
    motor_crash0(crash_rec.pc); motor_crash1(crash_rec.pc); /* kept until power-off */
    if (!(crash_rec.ipsr & 0x80000000u)) { crash_boot = 1; crash_rec.ipsr |= 0x80000000u; }
  }
  iwdg_init();

  uint32_t last_ms = 0, last_isr = 0;
  while (1) {
    temp_update();
    motor_poll0();
    motor_poll1();
    link_poll();
    if (ms_tick != last_ms) {
      last_ms++;
      link_1ms();
      motor_1ms0();
      motor_1ms1();
      if ((last_ms % 10u) == 0u) {
        uint32_t c = isr_cnt;
        if (c != last_isr) IWDG_KR = 0xAAAAu;             /* only feed while the motor ISR runs */
        last_isr = c;
      }
    }
  }
}
