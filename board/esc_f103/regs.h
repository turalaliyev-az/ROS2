/* Minimal STM32F103 / GD32F103 register definitions (bare-metal) */
#ifndef REGS_H
#define REGS_H
#include <stdint.h>

#define REG(a) (*(volatile uint32_t *)(a))

/* ---- RCC ---- */
#define RCC_BASE     0x40021000u
#define RCC_CR       REG(RCC_BASE + 0x00)
#define RCC_CFGR     REG(RCC_BASE + 0x04)
#define RCC_AHBENR   REG(RCC_BASE + 0x14)
#define RCC_APB2ENR  REG(RCC_BASE + 0x18)
#define RCC_APB1ENR  REG(RCC_BASE + 0x1C)
#define RCC_CSR      REG(RCC_BASE + 0x24)

/* ---- FLASH (same as F0) ---- */
#define FLASH_ACR    REG(0x40022000u)
#define FLASH_KEYR   REG(0x40022004u)
#define FLASH_SR     REG(0x4002200Cu)
#define FLASH_CR     REG(0x40022010u)
#define FLASH_AR     REG(0x40022014u)

/* ---- GPIO (F1 style: 4 config bits per pin) ---- */
typedef struct { volatile uint32_t CRL, CRH, IDR, ODR, BSRR, BRR, LCKR; } GPIO_t;
#define GPIOA ((GPIO_t *)0x40010800u)
#define GPIOB ((GPIO_t *)0x40010C00u)
#define GPIOC ((GPIO_t *)0x40011000u)
#define GPIOD ((GPIO_t *)0x40011400u)
#define AFIO_MAPR    REG(0x40010004u)
#define GP_IN_ANALOG 0x0u
#define GP_IN_FLOAT  0x4u
#define GP_IN_PULL   0x8u      /* + ODR bit: 1 = up, 0 = down */
#define GP_OUT       0x2u      /* push-pull 2 MHz */
#define GP_AF        0xBu      /* alternate push-pull 50 MHz */

/* ---- Timers ---- */
typedef struct {
  volatile uint32_t CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER, CNT, PSC, ARR, RCR,
                    CCR1, CCR2, CCR3, CCR4, BDTR, DCR, DMAR;
} TIM_t;
#define TIM1  ((TIM_t *)0x40012C00u)
#define TIM8  ((TIM_t *)0x40013400u)
#define TIM3  ((TIM_t *)0x40000400u)

/* ---- ADC1 / ADC2 ---- */
typedef struct {
  volatile uint32_t SR, CR1, CR2, SMPR1, SMPR2, JOFR[4], HTR, LTR, SQR1, SQR2, SQR3, JSQR, JDR[4], DR;
} ADC_t;
#define ADC1  ((ADC_t *)0x40012400u)
#define ADC2  ((ADC_t *)0x40012800u)

/* ---- DMA1 channel 1 ---- */
#define DMA1_ISR     REG(0x40020000u)
#define DMA1_IFCR    REG(0x40020004u)
#define DMA1_CCR1    REG(0x40020008u)
#define DMA1_CNDTR1  REG(0x4002000Cu)
#define DMA1_CPAR1   REG(0x40020010u)
#define DMA1_CMAR1   REG(0x40020014u)

/* ---- IWDG ---- */
#define IWDG_KR      REG(0x40003000u)
#define IWDG_PR      REG(0x40003004u)
#define IWDG_RLR     REG(0x40003008u)

/* ---- DBGMCU ---- */
#define DBGMCU_CR    REG(0xE0042004u)

/* ---- Core ---- */
#define NVIC_ISER0   REG(0xE000E100u)
#define NVIC_IPR8(n) (*(volatile uint8_t *)(0xE000E400u + (n)))
#define SYST_CSR     REG(0xE000E010u)
#define SYST_RVR     REG(0xE000E014u)
#define SYST_CVR     REG(0xE000E018u)
#define SCB_SHPR3    REG(0xE000ED20u)
#define SCB_AIRCR    REG(0xE000ED0Cu)

#define IRQ_DMA1_CH1  11

static inline void nvic_enable(uint32_t irq, uint32_t prio /*0..15*/) {
  NVIC_IPR8(irq) = (uint8_t)(prio << 4);
  NVIC_ISER0 = 1u << irq;
}
#endif
