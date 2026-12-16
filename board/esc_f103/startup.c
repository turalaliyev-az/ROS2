/* Startup code + vector table for STM32F103xE / GD32F103RC (Cortex-M3) */
#include <stdint.h>
#include "esc.h"

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
extern int main(void);

void Reset_Handler(void);
void Default_Handler(void);
void HardFault_Handler(void);

void NMI_Handler(void)               __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void)               __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void)            __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)           __attribute__((weak, alias("Default_Handler")));
void DMA1_Channel1_IRQHandler(void)  __attribute__((weak, alias("Default_Handler")));
void USART2_IRQHandler(void)         __attribute__((weak, alias("Default_Handler")));

/* ---- crash handling ----
   Any fault (or an interrupt without a handler): all MOSFETs off at once, note where it happened in
   RAM that the startup code does not clear, then reset. After the reset the firmware reports the
   address (protocol: RESET_CAUSE = CRASH, CRASH_PC) and runs normally again. */
__attribute__((section(".noinit"))) crash_t crash_rec;

__attribute__((used)) void fault_c(uint32_t *sp, uint32_t ipsr) {
  *(volatile uint32_t *)(0x40012C44u) &= ~(1u << 15);   /* TIM1->BDTR MOE = 0: right motor off */
  *(volatile uint32_t *)(0x40013444u) &= ~(1u << 15);   /* TIM8->BDTR MOE = 0: left motor off */
  uint32_t n = (crash_rec.magic == CRASH_MAGIC && crash_rec.check == ~crash_rec.pc) ? crash_rec.count : 0;
  int ok = ((uint32_t)sp >= 0x20000000u && (uint32_t)sp <= 0x2000BFE0u);
  crash_rec.pc = ok ? sp[6] : 0xFFFFFFFFu;
  crash_rec.lr = ok ? sp[5] : 0;
  crash_rec.ipsr = ipsr;
  crash_rec.count = n + 1;
  crash_rec.check = ~crash_rec.pc;
  crash_rec.magic = CRASH_MAGIC;
  __asm volatile ("dsb");
  *(volatile uint32_t *)0xE000ED0Cu = 0x05FA0004u;      /* AIRCR: SYSRESETREQ */
  while (1) { }
}
__attribute__((naked)) void HardFault_Handler(void) {
  __asm volatile (
    "movs r0, #4      \n"
    "mov  r1, lr      \n"
    "tst  r0, r1      \n"
    "beq  1f          \n"
    "mrs  r0, psp     \n"
    "b    2f          \n"
    "1: mrs r0, msp   \n"
    "2: mrs r1, ipsr  \n"
    "ldr  r2, =fault_c\n"
    "bx   r2          \n");
}
/* unexpected interrupt: same path (LR still holds EXC_RETURN, IPSR tells which one) */
__attribute__((naked)) void Default_Handler(void) {
  __asm volatile ("ldr r0, =HardFault_Handler\n"
                  "bx  r0                    \n");
}

/* stack use: paint the free RAM at boot, count what was never overwritten */
extern uint32_t _end_noinit;
#define STACK_PAINT 0x5AC3A55Cu
static void stack_paint(void) {
  uint32_t *p = &_end_noinit, *sp;
  __asm volatile ("mov %0, sp" : "=r"(sp));
  while (p < sp - 16) *p++ = STACK_PAINT;
}
uint16_t stack_free_bytes(void) {
  const uint32_t *p = &_end_noinit;
  while (p < (const uint32_t *)0x2000C000u && *p == STACK_PAINT) p++;
  return (uint16_t)((uint32_t)p - (uint32_t)&_end_noinit);
}

__attribute__((section(".isr_vector"), used))
void (*const vector_table[16 + 60])(void) = {
  (void (*)(void))(&_estack),
  Reset_Handler,
  NMI_Handler,
  HardFault_Handler,
  Default_Handler, Default_Handler, Default_Handler,   /* MemManage, BusFault, UsageFault */
  0, 0, 0, 0,
  SVC_Handler,
  Default_Handler,                                     /* DebugMon */
  0,
  PendSV_Handler,
  SysTick_Handler,
  /* IRQs 0..59: only DMA1 channel 1 (11) and USART2 (38) are used, every other one ends in the crash path */
  Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,   /* 0..4   */
  Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,   /* 5..9   */
  Default_Handler, DMA1_Channel1_IRQHandler, Default_Handler, Default_Handler,         /* 10..13 */
  Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,   /* 14..18 */
  Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,   /* 19..23 */
  Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,   /* 24..28 */
  Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,   /* 29..33 */
  Default_Handler, Default_Handler, Default_Handler, Default_Handler, USART2_IRQHandler, /* 34..38: 38 = USART2 */
  Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,   /* 39..43 */
  Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,   /* 44..48 */
  Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,   /* 49..53 */
  Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,   /* 54..58 */
  Default_Handler                                                                       /* 59     */
};

void Reset_Handler(void) {
  uint32_t *src = &_sidata, *dst = &_sdata;
  while (dst < &_edata) *dst++ = *src++;
  for (dst = &_sbss; dst < &_ebss; ) *dst++ = 0;
  stack_paint();
  main();
  while (1) { }
}
