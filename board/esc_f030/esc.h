/* Shared state of the ESC firmware (main.c) and the protocol link (link.c) */
#ifndef ESC_H
#define ESC_H
#include <stdint.h>

typedef struct {
  uint32_t magic;                  /* 0xE5CF0300 */
  /* settings (RAM only, can be changed live over SWD) */
  uint8_t  hall_perm;              /* 0..5 hall order permutation */
  uint8_t  hall_inv;               /* 1 = invert hall signals (EFeru default) */
  uint8_t  dir_inv;                /* 1 = reverse motor direction */
  uint8_t  test_en;                /* 0xA5 = bench test override active */
  int16_t  test_cmd;               /* command used while test_en==0xA5 */
  uint16_t test_ms;                /* test override auto-expires */
  int16_t  cmd_limit;              /* max |command| */
  uint16_t chop_thr;
  uint16_t adc_trig;
  /* status */
  uint16_t pwm_us;                 /* filtered pulse width (median) */
  uint8_t  sig_ok, armed, pwm_ch, hall;
  int16_t  target, cmd;
  int16_t  n_mot;
  uint8_t  err, enabled;
  uint8_t  cfg_cmd;                /* 32: write 0x5A = save settings to flash */
  uint8_t  cfg_status;             /* 33: 1 loaded from flash, 2 saved, 3 save failed, 0 defaults */
  uint16_t adc[3];                 /* PB1, PB0, PA1 */
  uint16_t off[2];
  int16_t  cur0, cur1;
  int16_t  cur0_max, cur1_max;
  uint16_t batt;
  uint16_t isr_us, isr_us_max;
  uint16_t pad2;
  uint32_t isr_cnt, chop_cnt, pulses_ok, pulses_bad;
  uint32_t hall_changes;           /* offset 76 */
  int16_t  a_elec;                 /* offset 80 */
  int16_t  n_mot_raw;              /* offset 82 */
  /* closed loop (rover / robot arm) */
  uint8_t  ctrl_mode;              /* 84: 0 = voltage, 1 = speed (rover), 2 = position (robot arm) */
  uint8_t  hold;                   /* 85: 1 = holding position */
  int8_t   pos_sign;               /* 86: +1/-1 so that positive command = position increases */
  uint8_t  st_trip;                /* 87: 1 = stepper runaway caught, output off until disabled */
  int32_t  pos;                    /* 88: hall steps (6 per electrical rev) */
  int32_t  pos_tgt;                /* 92 */
  int16_t  rpm_tgt;                /* 96 */
  int16_t  n_max;                  /* 98: speed limit [rpm] */
  uint16_t spd_kff, spd_kp, spd_ki;/* 100,102,104  (Q8) */
  uint16_t pos_kp, pos_ki, pos_kd; /* 106,108,110  (Q8) */
  int16_t  pos_range;              /* 112: PWM 1000..2000 us = 0..pos_range steps (0..360 deg) */
  uint16_t st_cal_n;               /* 114: hall edges seen in the last calibration */
  /* closed-loop STEPPER mode (ctrl_mode 3): the field is turned like a microstepping driver,
     halls check that the rotor follows. Angles in 1/64 electrical degree (23040 = 1 el. rev). */
  int32_t  th_cmd;                 /* 116: field position (rotor coordinates), follows the profile */
  int32_t  th_tgt;                 /* 120: target */
  int32_t  st_vel;                 /* 124: profile speed, Q8 units/ms */
  int16_t  cal_off;                /* 128: field angle = cal_off + step_dir * th  (from calibration) */
  int8_t   step_dir;               /* 130 */
  uint8_t  st_raw;                 /* 131: 0 not calibrated, 1 raw field (=th_tgt), 2 start auto-calibration,
                                              3 calibrating, 4 calibrated OK, 5 calibration failed */
  uint16_t amp_hold, amp_run, amp_max, amp_now;   /* 132..138: field voltage (0..1000) */
  uint16_t st_vmax;                /* 140: units/ms   (345600 units = 1 wheel turn) */
  uint16_t st_acc;                 /* 142: Q8 units/ms per ms */
  int16_t  lag;                    /* 144: following error (units): 0 while the halls agree with th_cmd */
  uint16_t slip_cnt;               /* 146: step losses caught and corrected */
  int32_t  home;                   /* 148: field position that is 0 degrees ("this place = 0") */
  uint8_t  st_sub;                 /* 152: stepper: 0 = angle (0..360), 1 = continuous forward / reverse */
  uint8_t  jog_on;                 /* 153: 1 = continuous rotation is running (any source) */
  int16_t  jog_rpm10;              /* 154: commanded continuous speed, 0.1 rpm (+ forward, - reverse) */
  int16_t  temp_c10;               /* 156: MCU (board) temperature, 0.1 degC */
  uint16_t stack_free;             /* 158: stack bytes never used since boot */
  uint32_t crash_pc;               /* 160: PC of the last HardFault (0 = none since power-on) */
  int16_t  temp_max;               /* 164: over-temperature limit, 0.1 degC (output off above) */
  uint8_t  overtemp;               /* 166: 1 = output off, board too hot (clears 10 degC lower) */
  uint8_t  boot_mode;              /* 167: saved power-up mode: 0 = default, else ctrl_mode + 1 */
  uint16_t st_kp;                  /* 168: stepper torque per following error, Q12 amp/unit */
  uint16_t st_ki;                  /* 170: integral, Q16 amp/unit/ms */
  uint16_t st_kd;                  /* 172: damping, Q8 amp/rpm */
  uint16_t ctl_us_max;             /* 174: longest 1 kHz control step, us (ISR time included) */
  uint16_t set_fix;                /* 176: garbled settings found and put right */
  uint16_t pad4;
} dbg_t;

extern volatile dbg_t dbg;

/* stepper geometry */
#define EL_REV   23040                    /* 360 el. degrees * 64 */
#define SECTOR   3840                     /* one hall step = 60 el. degrees */

/* ---- protocol link -> motor (written by link.c, read by the 1 kHz control) ---- */
extern volatile uint8_t  link_en;         /* master enabled the joint */
extern volatile uint8_t  link_direct;     /* streaming: field follows link_tgt every ms */
extern volatile uint8_t  link_cal;        /* IDENT: run the auto-calibration */
extern volatile uint8_t  link_qs;         /* quick stop: use acc_stop */
extern volatile uint8_t  link_sync;       /* set link_tgt = field position on (re)enable */
extern volatile int32_t  link_tgt;        /* field units (absolute, like th_cmd) */
extern volatile int32_t  link_vel;        /* Q8 field units / ms (stream velocity) */
extern volatile uint8_t  link_fault;      /* CP fault bits */
extern volatile uint16_t link_acc_stop;   /* Q8 units/ms^2 */
extern volatile uint8_t  link_jog;        /* continuous rotation (JOG_VEL parameter) */
extern volatile int32_t  link_jog_v;      /* Q8 field units / ms, signed */

void link_init(void);
void link_poll(void);                     /* main loop: RX bytes -> frames -> protocol */
void link_1ms(void);                      /* start of the 1 kHz control step */
void drive_pulse(uint16_t us);             /* main.c: servo value that came over the UART */
void pa2_pwm_input(uint8_t on);            /* main.c: 1 = PA2 listens for servo pulses, 0 = released */
void link_slip(void);                     /* stepper lost a step while the link drives it */

/* crash record (startup.c): survives the reset that follows a HardFault */
typedef struct { uint32_t magic, pc, lr, ipsr, count, check; } crash_t;
#define CRASH_MAGIC 0xC4A5F00Du
extern crash_t crash_rec;
extern uint8_t crash_boot;                 /* 1 = this start follows a crash */
uint16_t stack_free_bytes(void);

/* settings page (main.c) */
typedef struct {
  uint32_t magic;
  int16_t  cal_off; int8_t step_dir; uint8_t calibrated;
  uint16_t amp_hold, amp_run, amp_max, st_vmax, st_acc, pos_range;
  uint8_t  node_id; int8_t motor_dir; uint16_t gear;        /* link */
  int32_t  pos_min, pos_max;                                /* cdeg */
  uint16_t acc_stop; uint8_t boot_mode, boot_sub;           /* boot: 0 = default, else mode + 1 */
  int16_t  temp_max; uint16_t pad;                          /* 0.1 degC */
  uint32_t check;
} cfg_t;
extern cfg_t cfg_link;                     /* link part of the settings (node id, limits ...) */
int  cfg_save(void);                       /* 1 = ok */
void cfg_erase(void);

#endif
