/* board.c <-> motor.c (compiled twice: names ending in 0 = left, 1 = right) */
#ifndef BOARD_H
#define BOARD_H
#include <stdint.h>
extern volatile uint32_t ms_tick;
void motors_off(void);                    /* both MOE off (flash write); the ISR turns them back on */
void motor_isr0(uint16_t a_ph, uint16_t a_dc, uint16_t a_bat);
void motor_isr1(uint16_t a_ph, uint16_t a_dc, uint16_t a_bat);
void motor_1ms0(void);  void motor_1ms1(void);
void motor_init0(void); void motor_init1(void);
void motor_poll0(void); void motor_poll1(void);
void motor_temp0(int16_t t10); void motor_temp1(int16_t t10);
void motor_crash0(uint32_t pc); void motor_crash1(uint32_t pc);
extern volatile int32_t odo_q80, odo_q81;  /* odometry of each wheel: hall steps * 256, interpolated */
void link_init(void); void link_poll(void); void link_1ms(void);   /* link_f103.c: USART2 to the ESP */
#endif
