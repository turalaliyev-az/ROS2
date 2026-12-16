/*
 * Two-motor version for the "gen 1" hoverboard MAIN board (one board, two wheels):
 * GD32F103RCT6 / STM32F103RCT6, same layout as EFeru hoverboard-firmware-hack-FOC, BOARD_VARIANT 0.
 * Motor control = EFeru BLDC_controller (from ../Src), Sinusoidal + Voltage mode, hall sensors.
 * No servo / UART input: the motors are driven from the ST-Link monitor only (esc_monitor.py --f103).
 *
 * Pin map (Inc/defines.h of the EFeru firmware):
 *   LEFT  motor : TIM8  high PC6 PC7 PC8,  low PA7 PB0 PB1   halls PB5 PB6 PB7
 *                 current: PC0 (DC link), PA0 / PC3 (phase A / B)
 *   RIGHT motor : TIM1  high PA8 PA9 PA10, low PB13 PB14 PB15  halls PC10 PC11 PC12
 *                 current: PC1 (DC link), PC4 / PC5 (phase B / C)
 *   Battery PC2, power latch PA5 (driven high), button PA1, buzzer PA4, LED PB2
 */
#ifndef ESC_CONFIG_H
#define ESC_CONFIG_H

#define SYSCLK_HZ           64000000u
#define PWM_FREQ            16000u                          /* BLDC_controller is tuned for 16 kHz */
#define PWM_ARR             (SYSCLK_HZ / 2u / PWM_FREQ)     /* 2000, center aligned (EFeru pwm_res) */
#define PWM_DEADTIME        48                              /* 750 ns, EFeru DEAD_TIME */
#define PWM_TOP_MARGIN      30                              /* keep bootstrap caps charged */
#define ADC_TRIG_DEFAULT    (PWM_ARR - 40)                  /* sample when the low sides conduct */

/* ---------- hall sensors (found by bench test for this motor + board) ---------- */
#define HALL_PERM           0       /* order of the three signals, 0..5                             */
#define HALL_INV            1       /* 1 = signals inverted                                         */

/* ---------- motor control ---------- */
#define CTRL_TYP            1       /* 0 = COM, 1 = SIN (recommended, smooth), 2 = FOC (needs 2 phase currents - not on this board) */
#define CTRL_MOD            1       /* 1 = VOLTAGE mode (like a normal ESC) */
#define DIAG_ENA            1       /* hall / blocked motor diagnostics -> motor off on error */
#define FIELD_WEAK_ENA      0
#define CMD_MAX             1000    /* full scale command */

/* current chopping: |ADC - offset| above this -> PWM off for that cycle */
#define CHOP_THRESHOLD      1000    /* DC link current, 50 counts/A (EFeru A2BIT_CONV): 20 A */

/* ---------- PWM (RC servo signal) input ---------- */
#define PWM_IN_ON_PA2       1       /* 1: PA2 (connector K6, pin 3) is a PWM input too, for the ESP32. 3.3 V ONLY.
                                       It turns into the UART TX while drive frames arrive on PA3 (link.c).
                                       0: PA2 = UART TX                                             */
#define PWM_IN_BIDIRECTIONAL 1      /* 1: 1000us = full reverse, 1500us = stop, 2000us = full forward
                                       0: 1000us = stop, 2000us = full forward                      */
#define PWM_IN_MIN_US       1000
#define PWM_IN_MID_US       1500
#define PWM_IN_MAX_US       2000
#define PWM_IN_DEADBAND_US  40      /* +-40us around neutral (or above MIN) = motor stop */

/* noise protection */
#define PWM_VALID_MIN_US    850     /* narrower pulses are noise -> ignored                     */
#define PWM_VALID_MAX_US    2150    /* wider pulses are noise -> ignored                        */
#define PWM_PERIOD_MIN_US   2500    /* pulses repeating faster than 400 Hz -> noise             */
#define PWM_PERIOD_MAX_US   30000   /* slower than ~33 Hz -> invalid                            */
#define PWM_GOOD_PULSES     5       /* consecutive valid pulses needed to accept the signal      */
#define PWM_TIMEOUT_MS      100     /* no valid pulse for this long -> motor off (failsafe)      */
#define ARM_NEUTRAL_MS      500     /* stick must be at neutral this long before motor is armed  */
#define CMD_FILTER_SHIFT    3       /* low-pass on the command (higher = smoother/slower)        */
#define CMD_RAMP_PER_MS     4       /* max command change per ms (1000 in 250 ms)                */


/* ---------- closed loop: rover (speed) / robot arm (position) ---------- */
#define CTRL_LOOP_DEFAULT   1       /* 0 = voltage (plain ESC), 1 = SPEED (rover), 2 = POSITION (robot arm) */
#define N_MAX_RPM           300     /* speed limit; speed mode: full stick = +-N_MAX_RPM            */
#define POS_RANGE_STEPS     90      /* angle mode: PWM 1000..2000 us = 0..90 steps = 0..360 deg       */
#define POS_DEADBAND        1       /* +-1 hall step: no correction -> no buzzing/hunting at rest     */
#define HOLD_RPM            35      /* speed mode: below this with zero command -> hold position (v2: was 15) */
#define SPD_RAMP_RPM_PER_MS 1       /* acceleration limit (1000 rpm/s)                                */
#define POS_RAMP_STEPS_PER_MS 1
/* gains, Q8 fixed point (256 = 1.0) -- can be tuned live from the monitor */
#define SPD_KFF_Q8          640     /* 2.5 cmd per rpm (feed-forward, from bench test 400 rpm @ 1000) */
/* v2 (rover): were 256 and 8, tuned with the wheels in the air. Under the robot's weight that swings: asked for
   0.10 m/s the wheels ran 0.03..0.20 m/s, at 0.05 m/s they stopped and jumped (measured 2026-12-16). */
#define SPD_KP_Q8           1280    /* 5.0 cmd per rpm error */
#define SPD_KI_Q8           4       /* integral per ms */
#define POS_MIN_RPM         12      /* minimum approach speed outside the deadband */
#define POS_KP_Q8           1536    /* 6 rpm speed target per step of position error (cascade) */
#define POS_KI_Q8           0       /* unused (speed loop integrator holds the load) */
#define POS_KD_Q8           0       /* unused */

/* ---------- closed-loop stepper (ctrl_mode 3) ---------- */
#define ST_CAL_OFF_DEFAULT  0       /* set by the calibration (monitor / bench)                     */
#define ST_DIR_DEFAULT      1
#define ST_AMP_HOLD         20      /* field voltage when standing still (0..1000) - keep low: heat  */
#define ST_AMP_RUN          40      /* while moving                                                  */
#define ST_AMP_MAX          80      /* boost when the rotor lags (load)                              */
#define ST_AMP_CAL          110     /* field voltage during auto-calibration                         */
#define ST_HOLD_DELAY_MS    500     /* run -> hold current after standing this long                 */
#define ST_VMAX             300     /* units/ms: 345600 units = 1 turn -> ~52 rpm                     */
#define ST_ACC_Q8           256     /* 1 unit/ms per ms                                              */
#define ST_VMAX_LIMIT       864     /* 150 rpm: 24 V main board, measured: 300 rpm loses steps        */
#define ST_KP               200     /* torque per following error: 60 el.deg (4 deg of wheel) -> 187  */
#define ST_KI               40      /* integral (load): 60 el.deg for 100 ms -> 234                   */
#define ST_KD               256     /* damping: 1.0 amp per rpm of speed error                       */
#define ST_ADV_HYST         384     /* phase advance: 6 el.deg for the hall hysteresis ...           */
#define ST_ADV_RAMP_RPM     30      /* ... fully applied from this speed                             */
#define ST_ADV_PER_RPM      655     /* + 0.04 el.deg per rpm (Q8 units): 300 rpm -> 18 deg in total  */
#define ST_FF_LEAD_RPM      40      /* back-EMF feed-forward leads the measured speed at most this   */
#define ST_BATT_REF         746     /* battery ADC reading all stepper amplitudes were tuned at      */
#define ST_RUN_RPM          80      /* runaway guard: this much faster than commanded ...            */
#define ST_RUN_MS           30      /* ... for this long -> output off                               */
#define ST_STALL_MS         3000    /* this long at the torque limit -> half torque (heat)           */
#define ST_SLIP_UNITS       11520   /* 180 el. deg behind -> step loss -> resync                     */

/* ---- protocol link: motor_driver_sim joint protocol over UART (link.c) ---- */
#define LINK_BAUD        115200u     /* USART2 PA2 = TX (K6 pin 3), PA3 = RX (K6 pin 2), 8N1, 3.3 V ONLY */
#define DRIVE_REVERT_MS  500u        /* no ESP drive frame for this long: PA2 is the PWM input again */
#define LINK_GAP_MS      3u          /* silence that ends a half-received frame */
#define LINK_SLOT_US     200u        /* RS-485: STATUS delay per slot in a STREAM group */
#define ST_STREAM_ACC    8           /* stream tracking: accel limit = 8 x ST_ACC */
#define TEMP_MAX_C10     850         /* over-temperature: output off above 85.0 degC (MCU die,
                                        on the same board as the MOSFETs), back on 10 degC lower */
#define LINK_RS485_DE    0           /* 1 = drive an RS-485 transceiver DE pin on PB10 */

#define ADC_TOTAL_CONV_TIME 80          /* TIM8 starts this far ahead of TIM1 (EFeru) */
#define BATT_ADC_PER_V      37          /* EFeru: 1492 counts = 40.00 V */

#endif
