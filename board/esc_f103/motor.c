/*
 * One motor of the two-motor main board (GD32F103 / STM32F103). This file is compiled twice:
 * -DMOTOR=0 (left wheel, TIM8) and -DMOTOR=1 (right wheel, TIM1). Everything static is per motor,
 * the few public names get the motor number appended (dbg -> dbg0 / dbg1 ...).
 * The control code is the one of the single-motor STM32F030 ESC (../esc_f030/main.c), unchanged
 * except for the hardware access.
 */
#include <stdint.h>
#include <string.h>
#include "regs.h"
#include "esc_config.h"
#include "BLDC_controller.h"
#include "rtwtypes.h"
#include "board.h"

#define CAT_(a, b) a##b
#define CAT(a, b) CAT_(a, b)
#define dbg          CAT(dbg, MOTOR)
#define motor_isr    CAT(motor_isr, MOTOR)
#define motor_1ms    CAT(motor_1ms, MOTOR)
#define motor_init   CAT(motor_init, MOTOR)
#define motor_poll   CAT(motor_poll, MOTOR)
#define motor_temp   CAT(motor_temp, MOTOR)
#define motor_crash  CAT(motor_crash, MOTOR)
#define odo_q8       CAT(odo_q8, MOTOR)
#if MOTOR == 0
#define DBG_SECTION  ".dbg0"
#define MTIM         TIM8
#define CFG_ADDR     0x0803F000u          /* last two 2 KB pages: one per motor */
#define HALL_READ()  ((GPIOB->IDR >> 5) & 7u)                         /* PB5 PB6 PB7 */
#else
#define DBG_SECTION  ".dbg1"
#define MTIM         TIM1
#define CFG_ADDR     0x0803F800u
#define HALL_READ()  ((GPIOC->IDR >> 10) & 7u)                        /* PC10 PC11 PC12 */
#endif
#define cfg_link     CAT(cfg_link, MOTOR)
#define cfg_save     CAT(cfg_save, MOTOR)
#define cfg_erase    CAT(cfg_erase, MOTOR)
#define link_tgt     CAT(link_tgt, MOTOR)
#define link_sync    CAT(link_sync, MOTOR)
#define link_slip    CAT(link_slip, MOTOR)
#define link_direct  CAT(link_direct, MOTOR)
#include "esc.h"
/* no joint protocol / UART on this board */
#define link_en       0
#define link_cal      0
#define link_qs       0
#define link_acc_stop 0
#define link_jog      0
#define link_jog_v    0
#define link_vel      0
volatile int32_t link_tgt; volatile uint8_t link_sync, link_direct;
void link_slip(void) { }

/* ---------------- BLDC controller model ---------------- */
extern P rtP_Left;                 /* default parameters (BLDC_controller_data.c) */
static RT_MODEL rtM_;
static RT_MODEL *const rtM = &rtM_;
static DW   rtDW;
static ExtU rtU;
static ExtY rtY;
volatile int32_t odo_q8;                  /* odometry, hall steps * 256 (link_f103.c) */
static int32_t odo_bnd; static int8_t odo_dir; static uint16_t odo_age, odo_period = 0xFFFFu;

/* ---------------- debug / tuning block (read & written over SWD) ---------------- */
#include "esc.h"


__attribute__((section(DBG_SECTION))) volatile dbg_t dbg = {
  .magic = 0xE5CF0300u, .hall_perm = HALL_PERM, .hall_inv = HALL_INV, .dir_inv = 0,
  .cmd_limit = CMD_MAX, .chop_thr = CHOP_THRESHOLD, .adc_trig = ADC_TRIG_DEFAULT,
  .ctrl_mode = CTRL_LOOP_DEFAULT, .pos_sign = 1, .n_max = N_MAX_RPM,
  .spd_kff = SPD_KFF_Q8, .spd_kp = SPD_KP_Q8, .spd_ki = SPD_KI_Q8,
  .pos_kp = POS_KP_Q8, .pos_ki = POS_KI_Q8, .pos_kd = POS_KD_Q8, .pos_range = POS_RANGE_STEPS,
  .cal_off = ST_CAL_OFF_DEFAULT, .step_dir = ST_DIR_DEFAULT,
  .amp_hold = ST_AMP_HOLD, .amp_run = ST_AMP_RUN, .amp_max = ST_AMP_MAX,
  .st_vmax = ST_VMAX, .st_acc = ST_ACC_Q8,
  .temp_max = TEMP_MAX_C10, .st_kp = ST_KP, .st_ki = ST_KI, .st_kd = ST_KD,
};

/* hall code (A | B<<1 | C<<2) -> sector 0..5, -1 = invalid */
static const int8_t hall_sector[8] = { -1, 0, 2, 1, 4, 5, 3, -1 };
static int8_t last_sector = -1;

/* ---------------- shared state ---------------- */
static volatile int16_t  isr_cmd;
static volatile uint8_t  isr_enable;
static uint32_t off_acc[2];
static uint16_t off_cnt;
static volatile int32_t batt_filt;
static volatile uint8_t  st_active;      /* ISR: stepper output instead of the model */
static volatile int32_t  st_fq8;         /* ISR: field angle, Q8 units, 0..EL_REV<<8 */
static volatile int32_t  st_inc;         /* ISR: field rotation per PWM cycle, Q8 units */
static volatile uint8_t  st_ticks;       /* ISR: cycles left before the rotation freezes (control stalled) */
static volatile int16_t  st_amp;
static volatile uint8_t  cfg_save_pending;   /* main loop writes the settings page */

static const uint8_t hall_map[6][3] = {
  {0,1,2},{0,2,1},{1,0,2},{1,2,0},{2,0,1},{2,1,0}
};

static inline int16_t iabs16(int16_t v) { return v < 0 ? -v : v; }
static inline int32_t clamp32(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* =====================================================================
 *  Motor control: called by the ADC DMA interrupt (board.c), 16 kHz
 *  a_ph = phase current ADC, a_dc = DC link current ADC, a_bat = battery ADC
 * ===================================================================== */
void motor_isr(uint16_t a_ph, uint16_t a_dc, uint16_t a_bat) {
  uint16_t t0 = (uint16_t)TIM3->CNT;
  dbg.isr_cnt++;

  /* current sensor offset calibration with PWM off */
  if (off_cnt < 1024) {
    MTIM->BDTR &= ~(1u << 15);
    off_acc[0] += a_ph;
    off_acc[1] += a_dc;
    if (++off_cnt == 1024) {
      dbg.off[0] = (uint16_t)(off_acc[0] >> 10);
      dbg.off[1] = (uint16_t)(off_acc[1] >> 10);
    }
    return;
  }

  int16_t c0 = (int16_t)(dbg.off[0] - a_ph);      /* EFeru sign: offset - reading */
  int16_t c1 = (int16_t)(dbg.off[1] - a_dc);
  batt_filt += (((int32_t)a_bat << 8) - batt_filt) >> 8;

  uint8_t en = isr_enable && (st_active || !rtY.z_errCode);

  /* level 2 protection: DC link current chopping (EFeru does the same) */
  if (!en || iabs16(c1) > (int16_t)dbg.chop_thr) {
    MTIM->BDTR &= ~(1u << 15);
    if (en) dbg.chop_cnt++;
  } else {
    MTIM->BDTR |= (1u << 15);
  }

  uint32_t hr = HALL_READ();
  uint8_t h[3];
  h[0] = (uint8_t)(hr & 1u);
  h[1] = (uint8_t)((hr >> 1) & 1u);
  h[2] = (uint8_t)((hr >> 2) & 1u);
#if HALL_INV
  h[0] ^= 1u; h[1] ^= 1u; h[2] ^= 1u;
#endif
  const uint8_t p = HALL_PERM;             /* constants in flash: a garbled SWD write cannot change them */

  rtU.b_motEna     = en;
  rtU.z_ctrlModReq = CTRL_MOD;
  rtU.r_inpTgt     = dbg.dir_inv ? -isr_cmd : isr_cmd;
  rtU.b_hallA      = h[hall_map[p][0]];
  rtU.b_hallB      = h[hall_map[p][1]];
  rtU.b_hallC      = h[hall_map[p][2]];
  rtU.i_phaAB      = c0;
  rtU.i_phaBC      = 0;
  rtU.i_DCLink     = c1;

  BLDC_controller_step(rtM);

  /* odometry: hall boundaries crossed (never folded, never reset by mode changes) + the part of the
     next step estimated from the time since the last edge (only while the wheel keeps its speed) */
  if (odo_age < 0xFFFFu) odo_age++;
  /* position counter from hall edges (+-1 step, skips/glitches ignored) */
  {
    int8_t sec = hall_sector[rtU.b_hallA | (rtU.b_hallB << 1) | (rtU.b_hallC << 2)];
    if (sec >= 0) {
      if (last_sector >= 0 && sec != last_sector) {
        int8_t d = (int8_t)(sec - last_sector);
        int8_t st = 0;
        if (d == 1 || d == -5) st = 1; else if (d == -1 || d == 5) st = -1;
        if (st) {
          dbg.pos += st * dbg.pos_sign;
          st *= dbg.pos_sign;
          odo_bnd += (st > 0) ? ((odo_dir < 0) ? 0 : 1) : ((odo_dir > 0) ? 0 : -1);   /* boundary index */
          odo_period = (odo_dir == st) ? odo_age : 0xFFFFu; odo_age = 0; odo_dir = st;
        }
      } else if (last_sector < 0) {
        dbg.pos = dbg.pos_sign * sec;     /* at power-up: counter = hall sector -> pos*60deg is an
                                             absolute electrical angle, calibration survives resets */
      }
      last_sector = sec;
    }
  }

  {
    int32_t f = 0;
    if (odo_dir && odo_period < 8000u) {                 /* moving faster than 1 step / 0.5 s */
      uint32_t a = odo_age < odo_period ? odo_age : odo_period;
      f = (int32_t)((a * 255u) / odo_period);
    }
    odo_q8 = odo_bnd * 256 + odo_dir * f;
  }

  /* model output is scaled for 2000 counts = our PWM_ARR */
  int32_t half = PWM_ARR / 2;
  int32_t da = rtY.DC_phaA, db = rtY.DC_phaB, dc = rtY.DC_phaC;
  if (st_active) {
    /* stepper: same 3-phase (3rd-harmonic) tables as the model, linear interpolation = microsteps */
    int32_t aq = st_fq8, amp = st_amp;
    int32_t a = aq >> 8;
    if (st_ticks) {                        /* the field turns 16 times per control step: no 1 ms stairs */
      st_ticks--;
      aq += st_inc;
      if (aq >= (EL_REV << 8)) aq -= EL_REV << 8; else if (aq < 0) aq += EL_REV << 8;
      st_fq8 = aq;
    }
    int32_t i = a >> 7, fr = a & 127, j = (i >= 180) ? 0 : i + 1;
    if (i > 180) { i = 0; j = 1; }
    const int16_t *TA = rtConstP.r_sin3PhaA_M1_Table, *TB = rtConstP.r_sin3PhaB_M1_Table,
                  *TC = rtConstP.r_sin3PhaC_M1_Table;
    da = (amp * (TA[i] + (((TA[j] - TA[i]) * fr) >> 7))) >> 14;
    db = (amp * (TB[i] + (((TB[j] - TB[i]) * fr) >> 7))) >> 14;
    dc = (amp * (TC[i] + (((TC[j] - TC[i]) * fr) >> 7))) >> 14;
  }
  MTIM->CCR1 = (uint32_t)clamp32(da + half, 0, PWM_ARR - PWM_TOP_MARGIN);
  MTIM->CCR2 = (uint32_t)clamp32(db + half, 0, PWM_ARR - PWM_TOP_MARGIN);
  MTIM->CCR3 = (uint32_t)clamp32(dc + half, 0, PWM_ARR - PWM_TOP_MARGIN);

  /* diagnostics */
  uint8_t hs = (uint8_t)(h[0] | (h[1] << 1) | (h[2] << 2));
  if (hs != dbg.hall) dbg.hall_changes++;
  dbg.hall = hs;
  dbg.a_elec = rtY.a_elecAngle;
  dbg.n_mot_raw = rtY.n_mot;
  dbg.n_mot = rtY.n_mot;          /* written here: main loop must not read rtY (not volatile) */
  dbg.err = rtY.z_errCode;
  dbg.adc[0] = a_dc; dbg.adc[1] = a_ph; dbg.adc[2] = a_bat;
  dbg.cur0 = c0; dbg.cur1 = c1;
  if (iabs16(c0) > dbg.cur0_max) dbg.cur0_max = iabs16(c0);
  if (iabs16(c1) > dbg.cur1_max) dbg.cur1_max = iabs16(c1);

  uint16_t dt = (uint16_t)((uint16_t)TIM3->CNT - t0);
  dbg.isr_us = dt;
  if (dt > dbg.isr_us_max) dbg.isr_us_max = dt;
}

static void bldc_init(void) {
  rtP_Left.b_angleMeasEna     = 0;
  rtP_Left.z_selPhaCurMeasABC = 0;
  rtP_Left.z_ctrlTypSel       = CTRL_TYP;
  rtP_Left.b_diagEna          = DIAG_ENA;
  rtP_Left.b_fieldWeakEna     = FIELD_WEAK_ENA;
  rtM->defaultParam = &rtP_Left;
  rtM->dwork        = &rtDW;
  rtM->inputs       = &rtU;
  rtM->outputs      = &rtY;
  BLDC_controller_initialize(rtM);
}

static int32_t i_spd, i_pos;     /* integrators, Q8 */
static int32_t hold_pos;
static uint8_t prev_mode = 0xFF;

/* speed loop: feed-forward + PI, output = voltage command */
static int32_t spd_ctrl(int32_t rpm_tgt, int32_t n, int32_t lim) {
  int32_t e = rpm_tgt - n;
  i_spd = clamp32(i_spd + e * dbg.spd_ki, -((int32_t)lim << 8), (int32_t)lim << 8);
  int32_t u = (rpm_tgt * dbg.spd_kff + e * dbg.spd_kp + i_spd) >> 8;
  return clamp32(u, -lim, lim);
}

/* position loop (cascade): position error -> speed target -> speed loop.
   deadband +-POS_DEADBAND steps: speed target 0, the speed integrator keeps the holding torque */
static int32_t pos_ctrl(int32_t e, int32_t n, int32_t lim) {
  /* hysteresis: drive until exactly on target, then stay quiet until pushed > POS_DEADBAND away */
  static uint8_t settled;
  if (settled) { if (e > POS_DEADBAND || e < -POS_DEADBAND) settled = 0; else e = 0; }
  else if (e == 0) settled = 1;
  int32_t rpm = clamp32((e * dbg.pos_kp) >> 8, -dbg.n_max, dbg.n_max);
  if (e > 0 && rpm < POS_MIN_RPM) rpm = POS_MIN_RPM;      /* enough to overcome friction for the last steps */
  if (e < 0 && rpm > -POS_MIN_RPM) rpm = -POS_MIN_RPM;
  return spd_ctrl(rpm, n, lim);
}

/* v2 (rover): standing still. The position loop above swings a 30 kg robot +-10 mm back and forth for up to
   3 s after every stop (model), and drives it back against whoever pushed it. Here the windings are shorted
   (a strong damper) plus a soft spring: HOLD_CMD_STEP per hall step from the second step on, so it stands on a
   slope too. Pushed harder than HOLD_CMD_MAX it yields, and stays where it was pushed to. */
#define HOLD_CMD_STEP 8                  /* of 1000, per 5.8 mm */
#define HOLD_CMD_MAX  140                /* with the resistance found on the robot (2026-12-16) 40 let it slide down a 5 % slope */
/* The shorted windings also take the last of the speed out (from HOLD_RPM): the speed loop's integrator, still
   full of braking, used to throw the robot 4-9 cm back. The place to keep is where the wheel comes to rest. */
#define HOLD_STILL_RPM 4
#define HOLD_CATCH_MS  400               /* on a slope it never quite rests: the spring takes it then */
static int8_t   hold_dir;
static uint16_t hold_ms;
static void rover_catch(int32_t n) {
  if (!dbg.hold) { dbg.hold = 1; hold_ms = 0; hold_dir = n > 0 ? 1 : -1; hold_pos = dbg.pos; }
  if (hold_ms >= HOLD_CATCH_MS) return;
  if (n * hold_dir <= HOLD_STILL_RPM) { hold_ms = HOLD_CATCH_MS; return; }
  hold_ms++;
  hold_pos = dbg.pos;
}
static int32_t rover_hold(void) {
  const int32_t m = HOLD_CMD_MAX / HOLD_CMD_STEP + 1;
  int32_t e = hold_pos - dbg.pos;
  if (e > m) { hold_pos = dbg.pos + m; e = m; }
  if (e < -m) { hold_pos = dbg.pos - m; e = -m; }
  int32_t u = e > 1 ? (e - 1) * HOLD_CMD_STEP : (e < -1 ? (e + 1) * HOLD_CMD_STEP : 0);
  i_spd = u * 256;                       /* driving off again starts with what holds it now */
  return u;
}

/* ---------------- closed-loop stepper ---------------- */

static uint32_t isqrt32(uint32_t x) {
  uint32_t r = 0, b = 1u << 30;
  while (b > x) b >>= 2;
  while (b) { if (x >= r + b) { x -= r + b; r = (r >> 1) + b; } else r >>= 1; b >>= 2; }
  return r;
}

/* rotor position from the hall counter, in the same units (centre of the current hall step) */
static inline int32_t rotor_th(void) { return dbg.pos * SECTOR + SECTOR / 2; }

static int32_t st_i;                       /* stepper load integrator, Q12 amplitude */
static uint8_t st_slipping;                /* field is being dragged along by the rotor */
static uint8_t st_run_ms;                  /* time the rotor has been running away */
static uint8_t st_loaded, st_fading;       /* standing load found / integrator fading at rest */
static uint16_t st_sat_ms;                 /* time at the torque limit */

static void stepper_reset_to_rotor(void) {
  dbg.th_cmd = rotor_th(); dbg.st_vel = 0; st_i = 0; st_slipping = 0; st_sat_ms = 0; st_loaded = 0; st_fading = 0;
}

/* All stepper amplitudes are meant for the supply they were tuned on (ST_BATT_REF). Scale them to the
   supply of now: same volts -> same torque, same current, and above all the right back-EMF. (A feed-
   forward that is too strong feeds itself through the measured speed: the motor runs away.) */
static int16_t st_scale_amp(int32_t amp) {
  int32_t b = clamp32(dbg.batt, ST_BATT_REF * 2 / 3, 4095);
  return (int16_t)clamp32(amp * ST_BATT_REF / b, 0, dbg.cmd_limit);
}

/* sine of 0..90 el. degrees (units 0..5760), Q12; error < 0.2 % (Bhaskara) */
static int32_t sin_q12(int32_t u) {
  int32_t x = u >> 4, p = x * (720 - x);                 /* quarter degrees */
  return (p << 14) / (648000 - p);
}
/* atan2 in field units (64 = 1 el. degree), error < 0.3 degree */
static int32_t atan2_u(int32_t y, int32_t x) {
  int32_t ay = y < 0 ? -y : y, ax = x < 0 ? -x : x, a;
  if (ax == 0 && ay == 0) return 0;
  int32_t r = (ay < ax) ? (ay << 12) / ax : (ax << 12) / ay;
  a = (r * (2880 + ((1001 * (4096 - r)) >> 12))) >> 12;
  if (ay >= ax) a = 5760 - a;
  if (x < 0) a = 11520 - a;
  return y < 0 ? -a : a;
}

/* auto-calibration: turn the field slowly 3 electrical revs forward and back, note the field angle at
   every hall edge -> direction and offset between hall position and field angle.
   returns the field angle to apply, or -1 when finished */
static int32_t cal_th, cal_ref, cal_sum, cal_fwd_dp;
static int32_t cal_last_pos;
static uint16_t cal_t, cal_n;
static uint8_t cal_phase;
static void cal_start(void) {
  cal_th = 0; cal_sum = 0; cal_n = 0; cal_phase = 0; cal_t = 0; cal_fwd_dp = 0; cal_last_pos = dbg.pos;
  dbg.st_raw = 3;
}
static void settings_accept(void);
static int32_t wrap_el(int32_t a) { a %= EL_REV; if (a < 0) a += EL_REV; return a; }
static void cal_edge(int32_t newpos, int32_t oldpos) {
  int32_t b = (newpos > oldpos ? newpos : oldpos) * SECTOR;     /* boundary in rotor units */
  int32_t dir = (cal_fwd_dp >= 0) ? 1 : -1;
  int32_t smp = wrap_el(cal_th - dir * b);
  if (cal_n == 0) cal_ref = smp;
  int32_t d = smp - cal_ref;                                     /* circular deviation from 1st */
  if (d > EL_REV / 2) d -= EL_REV; else if (d < -EL_REV / 2) d += EL_REV;
  cal_sum += d; cal_n++;
}
static void cal_step(void) {
  int32_t p = dbg.pos;
  cal_t++;
  if (cal_phase == 0) {                       /* align on angle 0 */
    if (cal_t >= 600) { cal_phase = 1; cal_t = 0; cal_last_pos = p; }
  } else if (cal_phase == 1) {                /* forward: only learn direction */
    cal_th += 32;
    if (p != cal_last_pos) { cal_fwd_dp += p - cal_last_pos; cal_last_pos = p; }
    if (cal_th >= 2 * EL_REV) { cal_phase = 2; cal_t = 0; }
  } else if (cal_phase == 2) {                /* forward again, now record edges */
    cal_th += 32;
    if (p != cal_last_pos) { cal_edge(p, cal_last_pos); cal_last_pos = p; }
    if (cal_th >= 4 * EL_REV) { cal_phase = 3; cal_t = 0; }
  } else if (cal_phase == 3) {                /* backward, record edges (cancels friction lag) */
    cal_th -= 32;
    if (p != cal_last_pos) { cal_edge(p, cal_last_pos); cal_last_pos = p; }
    if (cal_th <= 2 * EL_REV) { cal_phase = 4; }
  }
  if (cal_phase == 4) {
    dbg.st_cal_n = cal_n;
    int32_t dpa = cal_fwd_dp < 0 ? -cal_fwd_dp : cal_fwd_dp;
    if (cal_n >= 18 && dpa >= 8 && dpa <= 16) {             /* 2 el. revs = 12 hall steps expected */
      dbg.step_dir = (int8_t)(cal_fwd_dp > 0 ? 1 : -1);
      dbg.cal_off = (int16_t)wrap_el(cal_ref + cal_sum / cal_n);
      dbg.st_raw = 4; settings_accept();
      cfg_save_pending = 1;                                  /* keep it after power-off */
    } else {
      dbg.st_raw = 5;
    }
  }
}

static void stepper_1ms(uint8_t enable, uint8_t test, int16_t target, uint8_t just_entered) {
  if (dbg.st_vmax > ST_VMAX_LIMIT) dbg.st_vmax = ST_VMAX_LIMIT;
  if (dbg.st_acc == 0) dbg.st_acc = 1;
  static uint8_t was_en;
  static uint16_t still_ms;
  int32_t pp = dbg.pos_range / 6; if (pp < 1) pp = 1;      /* pole pairs (15) */

  if (dbg.st_raw == 3 && !enable) dbg.st_raw = 5;           /* calibration interrupted */
  if (!enable) { was_en = 0; st_run_ms = 0; dbg.st_trip = 0; st_amp = 0; dbg.amp_now = 0; stepper_reset_to_rotor(); dbg.th_tgt = dbg.th_cmd; return; }
  if (dbg.st_trip) {                                        /* runaway: output stays off until disabled */
    st_amp = 0; dbg.amp_now = 0; stepper_reset_to_rotor(); dbg.th_tgt = dbg.th_cmd; was_en = 0; return;
  }
  if (dbg.st_raw == 2) cal_start();
  if (dbg.st_raw == 3) {
    cal_step();
    st_amp = st_scale_amp(ST_AMP_CAL); dbg.amp_now = (uint16_t)st_amp;
    st_inc = 0; st_fq8 = wrap_el(cal_th) << 8;
    if (dbg.st_raw != 3) { st_amp = 0; was_en = 0; }      /* done: restart from the rotor */
    return;
  }
  if (dbg.st_raw != 4 && dbg.st_raw != 1) {                  /* not calibrated: output off */
    st_amp = 0; dbg.amp_now = 0; stepper_reset_to_rotor(); dbg.th_tgt = dbg.th_cmd; was_en = 0; return;
  }
  if (!was_en || just_entered) {
    stepper_reset_to_rotor(); dbg.th_tgt = dbg.th_cmd; still_ms = 0;
    if (link_en) link_sync = 1;
  }
  was_en = 1;
  if (link_sync) { link_tgt = dbg.th_cmd; link_direct = 0; link_sync = 0; }

  int32_t field, inc = 0;                      /* inc: Q8 units per ms */
  if (dbg.st_raw == 1 && test) {               /* manual: drive the field angle directly */
    dbg.th_cmd = dbg.th_tgt; dbg.st_vel = 0;
    field = dbg.th_tgt;
    st_amp = st_scale_amp(dbg.amp_hold);
  } else {
    /* ---- continuous rotation forward / reverse (jog) ---- */
    const int32_t turn = pp * EL_REV;                      /* field units per wheel turn */
    uint8_t jog;
    int32_t vj = 0;                                        /* Q8 units/ms, + forward */
    if (link_en) {
      jog = link_jog; vj = link_jog_v;
    } else {
      jog = (dbg.st_sub == 1);
      /* monitor: 0.1 rpm (signed);  PWM stick: 1000..1500..2000 us = full reverse .. stop .. full forward */
      int32_t rpm10 = test ? dbg.test_cmd
                           : (int32_t)target * ((int32_t)dbg.st_vmax * 600000 / turn) / CMD_MAX;
      vj = (int32_t)((int64_t)rpm10 * turn * 256 / 600000);
    }
    {
      int32_t vmax = (int32_t)dbg.st_vmax << 8;
      vj = clamp32(vj, -vmax, vmax);
    }
    static uint8_t was_jog;
    if (jog) {
      static int32_t jfrac;
      int32_t v = dbg.st_vel, acc = dbg.st_acc;
      if (v < vj) v = (v + acc > vj) ? vj : v + acc;
      else if (v > vj) v = (v - acc < vj) ? vj : v - acc;
      int32_t q = v + jfrac;
      int32_t step = q >> 8; jfrac = q - (step << 8);
      dbg.th_cmd += step;
      dbg.th_tgt = dbg.th_cmd;
      if (link_en) link_tgt = dbg.th_cmd;
      dbg.st_vel = v;
      dbg.jog_rpm10 = (int16_t)clamp32((int32_t)((int64_t)vj * 600000 / ((int64_t)turn * 256)), -32767, 32767);
      if (!link_en) {                                      /* keep "home" within one turn: angle mode never unwinds */
        while (dbg.th_cmd - dbg.home >= turn) dbg.home += turn;
        while (dbg.th_cmd - dbg.home < 0)     dbg.home -= turn;
      }
    } else if (was_jog) {
      dbg.jog_rpm10 = 0;
    }
    was_jog = jog;
    dbg.jog_on = jog;

    /* endless rotation: shift every position by 2048 turns long before int32 overflows
       (2048 turns = 1125 * 65536 cdeg: the protocol's 16-bit STATUS position stays continuous) */
    if (dbg.th_cmd > 2500 * turn || dbg.th_cmd < -2500 * turn) {
      int32_t k = (dbg.th_cmd > 0) ? -2048 : 2048;
      __asm volatile ("cpsid i");
      dbg.pos += k * dbg.pos_range;
      __asm volatile ("cpsie i");
      dbg.th_cmd += k * turn; dbg.th_tgt += k * turn; dbg.home += k * turn; link_tgt += k * turn;
    }
    if (link_en && (dbg.th_cmd - dbg.home > 2500 * turn || dbg.th_cmd - dbg.home < -2500 * turn))
      dbg.home += ((dbg.th_cmd - dbg.home) > 0 ? 2048 : -2048) * turn;

    if (jog) {
      /* target already set by the jog */
    } else if (link_en) {
      /* protocol master (UART): MOVE_TO target or the interpolated stream point */
      dbg.th_tgt = link_tgt;
    } else {
      /* target: degrees*10 (test) or PWM 1000..2000 us = 0..360 deg */
      int32_t deg10 = test ? dbg.test_cmd : ((int32_t)target + CMD_MAX) * 3600 / (2 * CMD_MAX);
      dbg.th_tgt = dbg.home + deg10 * pp * 32 / 5;   /* 1 mech degree = pp * 64 units */
    }

    /* trapezoidal motion profile (stepper-like accel / decel) */
    int32_t err = dbg.th_tgt - dbg.th_cmd;
    int32_t v = dbg.st_vel;                    /* Q8 units/ms */
    static int32_t pfrac;                      /* Q8 remainder: the profile speed is exact */
    if (jog) err = 0;                          /* the jog above already moved the field */
    int32_t acc = (link_en && link_qs && link_acc_stop > dbg.st_acc) ? link_acc_stop : dbg.st_acc;
    if (jog) {
      /* nothing: th_cmd / st_vel set by the jog */
    } else if (link_en && link_direct) {
      /* streaming: follow the interpolated master point with velocity feed-forward plus a P
         correction (time constant 8 ms), limited to ST_STREAM_ACC x the profile acceleration.
         A steady master is followed exactly; a jittery one (late / bunched frames) can no
         longer kick the field faster than the rotor can follow, so no step is lost. */
      static int32_t frac;
      int32_t vd = link_vel + clamp32(err, -(1 << 20), 1 << 20) * 32;
      int32_t vmax = (int32_t)dbg.st_vmax << 8;
      vd = clamp32(vd, -vmax, vmax);
      int32_t as = acc * ST_STREAM_ACC;
      if (v < vd) v = (v + as > vd) ? vd : v + as;
      else if (v > vd) v = (v - as < vd) ? vd : v - as;
      int32_t q = v + frac;
      int32_t step = q >> 8; frac = q - (step << 8);
      dbg.th_cmd += step;
    } else if (err == 0 && v > -acc && v < acc) {
      v = 0; pfrac = 0;
    } else {
      uint32_t ae = (uint32_t)(err < 0 ? -err : err);
      /* fastest speed that can still stop at the target: v^2 = 2*a*d  (Q8) */
      uint64_t pr = (uint64_t)ae * 2u * (uint32_t)acc;
      uint32_t vstop = isqrt32(pr > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)pr) << 4;
      int32_t vmax = (int32_t)dbg.st_vmax << 8;
      int32_t vd = (int32_t)(vstop < (uint32_t)vmax ? vstop : (uint32_t)vmax);
      if (err < 0) vd = -vd;
      if (v < vd) v = (v + acc > vd) ? vd : v + acc;
      else if (v > vd) v = (v - acc < vd) ? vd : v - acc;
      int32_t q = v + pfrac;
      int32_t step = q >> 8; pfrac = q - (step << 8);
      if (step == 0 && err != 0) step = (err > 0) ? 1 : -1;   /* creep the last units */
      if ((err > 0 && step > err) || (err < 0 && step < err)) { step = err; v = 0; pfrac = 0; }
      dbg.th_cmd += step;
    }
    dbg.st_vel = v;

    /* ---- closed loop: two voltages, like a servo drive --------------------------------------
       Vd along the commanded angle = microstep "spring" (fine positioning inside a hall step)
       Vq 90 el. deg ahead of the ROTOR = torque: back-EMF feed-forward + PID on the following error.
       The old controller had only the spring: at speed the back-EMF had to come from the lag, the
       rotor reached 90 deg (pull-out) at ~150 rpm and lost steps.
       Rotor estimate: the commanded angle itself while the halls agree with it, otherwise the nearest
       point of the hall step the rotor is really in - exact at every hall edge and free of steps. */
    const int32_t lo = dbg.pos * SECTOR;
    int32_t e = 0;
    if (dbg.th_cmd > lo + SECTOR) e = dbg.th_cmd - (lo + SECTOR);
    else if (dbg.th_cmd < lo)     e = dbg.th_cmd - lo;
    const int32_t n = dbg.n_mot * dbg.pos_sign;            /* measured rpm */

    if (e > ST_SLIP_UNITS || e < -ST_SLIP_UNITS) {
      /* overload / pushed away: the field waits for the rotor at full torque instead of running away.
         The target is absolute, so the profile returns to it when the load allows: nothing is lost */
      if (!st_slipping) { st_slipping = 1; dbg.slip_cnt++; if (link_en) link_slip(); }
      int32_t lim_e = e > 0 ? ST_SLIP_UNITS : -ST_SLIP_UNITS;
      dbg.th_cmd -= e - lim_e; e = lim_e;
      int32_t vm = (int32_t)((int64_t)n * turn * 256 / 60000);
      int32_t vmax = (int32_t)dbg.st_vmax << 8;
      v = clamp32(vm, -vmax, vmax); pfrac = 0; dbg.st_vel = v;
    } else if (e < SECTOR && e > -SECTOR) {
      st_slipping = 0;
    }
    /* runaway guard, independent of the tuning: faster than any command allows, or turning away from
       the commanded position -> output off until the master disables the drive */
    {
      const int32_t an = n < 0 ? -n : n, vmr = (int32_t)((int64_t)dbg.st_vmax * 60000 / turn);
      const int32_t vc = (int32_t)((int64_t)(v < 0 ? -v : v) * 60000 / ((int64_t)turn * 256));
      if (an > vmr + vmr / 4 + ST_RUN_RPM || (an > vc + ST_RUN_RPM && ((e > 0 && n < 0) || (e < 0 && n > 0)))) {
        if (++st_run_ms >= ST_RUN_MS) {
          dbg.st_trip = 1; dbg.slip_cnt++; if (link_en) link_slip();
          st_amp = 0; dbg.amp_now = 0; stepper_reset_to_rotor(); dbg.th_tgt = dbg.th_cmd;
          return;
        }
      } else st_run_ms = 0;
    }
    /* outside the commanded step the rotor is on average half a step further from the edge */
    e += clamp32(e, -SECTOR / 2, SECTOR / 2);
    dbg.lag = (int16_t)clamp32(e, -32767, 32767);

    /* spring: run level while moving, hold level when still */
    if (v != 0 || e != 0) still_ms = 0; else if (still_ms < 60000) still_ms++;
    const int32_t ad = (still_ms < ST_HOLD_DELAY_MS) ? dbg.amp_run : dbg.amp_hold;

    /* torque: amp_max is the limit on top of the back-EMF, i.e. a current limit.
       Long overload (blocked joint): half torque, so motor and MOSFETs do not cook */
    int32_t lim = dbg.amp_max;
    if (st_sat_ms >= ST_STALL_MS) lim >>= 1;
    const int32_t rpm_c = (int32_t)((int64_t)v * 60000 / ((int64_t)turn * 256));
    int32_t ki = e * dbg.st_ki;
    if ((e > 0 && st_i < 0) || (e < 0 && st_i > 0)) ki *= 4;   /* load gone: unwind quickly */
    st_i = clamp32(st_i + (ki >> 4), -(lim << 12), lim << 12);
    /* standing still inside the right hall step: let the integrator fade, so friction left over from
       the move does not pull the rotor off the exact microstep. If the rotor then sinks out of the
       step there is a real load (arm against gravity): keep the integrator, until the load reverses */
    if (st_i == 0 || (e > 0 && st_i < 0) || (e < 0 && st_i > 0)) st_loaded = 0;
    else if (v == 0 && e != 0 && st_fading) st_loaded = 1;
    if (v != 0) { st_fading = 0; if (e == 0) st_i -= st_i / 512; }   /* left over from accelerating */
    else if (e == 0 && !st_loaded) { st_fading = 1; st_i -= st_i / 128; if (st_i < 4096 && st_i > -4096) st_i = 0; }
    int32_t tq = ((e * dbg.st_kp) >> 12) + (st_i >> 12);
    tq += ((rpm_c - n) * dbg.st_kd) >> 8;
    if (tq >= lim || tq <= -lim) {
      tq = clamp32(tq, -lim, lim);
      if ((e > SECTOR || e < -SECTOR) && st_sat_ms < ST_STALL_MS) st_sat_ms++;
    }
    if (e == 0) st_sat_ms = 0;
    /* back-EMF of the measured speed; the command may lead it only a little (blocked wheel: no surge) */
    int32_t rpm_ff = clamp32(rpm_c, n - ST_FF_LEAD_RPM, n + ST_FF_LEAD_RPM);
    /* rotor faster than the command (or backwards): never feed its own speed back in full. Half of the
       excess can not sustain itself, even if the supply or the motor constant is off by a factor of 2 */
    if ((n > 0 && n > rpm_c) || (n < 0 && n < rpm_c)) {
      int32_t h = (rpm_c + n) / 2;
      if ((n > 0 && rpm_ff > h) || (n < 0 && rpm_ff < h)) rpm_ff = h;
    }
    const int32_t vq = tq + ((rpm_ff * dbg.spd_kff) >> 8);

    /* voltage vector relative to the rotor estimate */
    const int32_t es = clamp32(e, -5760, 5760), aes = es < 0 ? -es : es;
    int32_t sy = (ad * sin_q12(aes)) >> 12;
    const int32_t x = (ad * sin_q12(5760 - aes)) >> 12, y = (es < 0 ? -sy : sy) + vq;
    st_amp = st_scale_amp((int32_t)isqrt32((uint32_t)(x * x + y * y)));
    /* phase advance in the direction of rotation, measured on the bench: hall hysteresis (edges come
       late in both directions) + computing delay and winding inductance (proportional to speed) */
    const int32_t adv = clamp32(n, -ST_ADV_RAMP_RPM, ST_ADV_RAMP_RPM) * ST_ADV_HYST / ST_ADV_RAMP_RPM
                        + ((n * ST_ADV_PER_RPM) >> 8);
    field = dbg.cal_off + dbg.step_dir * (dbg.th_cmd - e + adv + atan2_u(y, x));
    /* between two control steps the field keeps turning with the rotor */
    inc = dbg.step_dir * (e == 0 ? v : (int32_t)((int64_t)n * turn * 256 / 60000));
  }
  field %= EL_REV; if (field < 0) field += EL_REV;
  __asm volatile ("cpsid i");
  st_fq8 = field << 8; st_inc = inc / 16; st_ticks = 24;
  __asm volatile ("cpsie i");
  dbg.amp_now = (uint16_t)st_amp;
}

/* ---------------- board temperature (MCU sensor, measured by board.c) ---------------- */
void motor_temp(int16_t t10) {
  dbg.temp_c10 = t10;
  if (!dbg.overtemp && dbg.temp_c10 > dbg.temp_max) dbg.overtemp = 1;
  else if (dbg.overtemp && dbg.temp_c10 < dbg.temp_max - 100) dbg.overtemp = 0;
  dbg.stack_free = stack_free_bytes();
}

/* ---------------- settings in the last flash page ---------------- */
#define CFG_MAGIC  0x53544333u            /* "STC3" (v3: + boot mode, temperature limit) */
cfg_t cfg_link = { .node_id = 1, .motor_dir = 1, .gear = 1000, .temp_max = TEMP_MAX_C10,
                   .pos_min = -1000000000, .pos_max = 1000000000, .acc_stop = 1024 };

static uint32_t cfg_sum(const cfg_t *c) {
  const uint32_t *w = (const uint32_t *)c; uint32_t x = 0;
  for (unsigned i = 0; i < (sizeof(cfg_t) / 4) - 1; i++) x += w[i] ^ (0x9E3779B9u * (i + 1));
  return ~x;
}
/* v1 record ("STC1", before the link settings): keep the calibration on upgrade */
typedef struct {
  uint32_t magic;
  int16_t  cal_off; int8_t step_dir; uint8_t calibrated;
  uint16_t amp_hold, amp_run, amp_max, st_vmax, st_acc, pos_range;
  uint32_t check;
} cfg_v1_t;
static void cfg_load(void) {
  const cfg_t *c = (const cfg_t *)CFG_ADDR;
  const cfg_v1_t *o = (const cfg_v1_t *)CFG_ADDR;
  if (o->magic == 0x53544331u) {
    const uint32_t *w = (const uint32_t *)o; uint32_t x = 0;
    for (unsigned i = 0; i < (sizeof(cfg_v1_t) / 4) - 1; i++) x += w[i] ^ (0x9E3779B9u * (i + 1));
    if (o->check != ~x) return;
    dbg.cal_off = o->cal_off; dbg.step_dir = o->step_dir;
    if (o->calibrated) dbg.st_raw = 4;
    dbg.amp_hold = o->amp_hold; dbg.amp_run = o->amp_run; dbg.amp_max = o->amp_max;
    dbg.st_vmax = o->st_vmax; dbg.st_acc = o->st_acc;
    if (o->pos_range >= 6 && o->pos_range <= 600) dbg.pos_range = (int16_t)o->pos_range;
    dbg.cfg_status = 1;
    return;
  }
  if (c->magic == 0x53544332u) {
    /* v2 record: same layout up to acc_stop, 4 bytes shorter (no boot mode / temperature limit) */
    const uint32_t *w = (const uint32_t *)c; uint32_t x = 0, n = (sizeof(cfg_t) / 4) - 2;
    for (unsigned i = 0; i < n; i++) x += w[i] ^ (0x9E3779B9u * (i + 1));
    if (w[n] != ~x) return;
  } else if (c->magic != CFG_MAGIC || c->check != cfg_sum(c)) {
    return;
  } else {
    if (c->boot_mode >= 1 && c->boot_mode <= 4) { dbg.ctrl_mode = (uint8_t)(c->boot_mode - 1); cfg_link.boot_mode = c->boot_mode; }
    if (c->boot_sub <= 1) { dbg.st_sub = c->boot_sub; cfg_link.boot_sub = c->boot_sub; }
    if (c->temp_max >= 400 && c->temp_max <= 1200) { dbg.temp_max = c->temp_max; cfg_link.temp_max = c->temp_max; }
  }
  dbg.cal_off = c->cal_off; dbg.step_dir = c->step_dir;
  if (c->calibrated) dbg.st_raw = 4;
  dbg.amp_hold = c->amp_hold; dbg.amp_run = c->amp_run; dbg.amp_max = c->amp_max;
  dbg.st_vmax = c->st_vmax; dbg.st_acc = c->st_acc;
  if (c->pos_range >= 6 && c->pos_range <= 600) dbg.pos_range = (int16_t)c->pos_range;
  if (c->node_id >= 1 && c->node_id <= 126) cfg_link.node_id = c->node_id;
  if (c->motor_dir == 1 || c->motor_dir == -1) cfg_link.motor_dir = c->motor_dir;
  if (c->gear >= 100) cfg_link.gear = c->gear;
  if (c->pos_min < c->pos_max) { cfg_link.pos_min = c->pos_min; cfg_link.pos_max = c->pos_max; }
  if (c->acc_stop) cfg_link.acc_stop = c->acc_stop;
  dbg.cfg_status = 1;
}
static void flash_page_erase_write(const uint16_t *src, unsigned n_half) {
  motors_off();                                                    /* both outputs off: the CPU stalls while the flash is busy */
  __asm volatile ("cpsid i");
  IWDG_KR = 0xAAAAu;
  FLASH_KEYR = 0x45670123u; FLASH_KEYR = 0xCDEF89ABu;
  while (FLASH_SR & 1u) {}
  FLASH_CR = 2u; FLASH_AR = CFG_ADDR; FLASH_CR = 2u | 0x40u;        /* PER + STRT: erase page */
  while (FLASH_SR & 1u) {}
  FLASH_SR = 0x34u; FLASH_CR = 1u;                                 /* PG */
  volatile uint16_t *dst = (volatile uint16_t *)CFG_ADDR;
  for (unsigned i = 0; i < n_half; i++) { dst[i] = src[i]; while (FLASH_SR & 1u) {} }
  FLASH_CR = 0x80u;                                                /* LOCK */
  IWDG_KR = 0xAAAAu;
  __asm volatile ("cpsie i");
}
/* called from the main loop (never from an ISR); motor output is off while the flash is busy */
int cfg_save(void) {
  cfg_t c = cfg_link;
  c.magic = CFG_MAGIC; c.cal_off = dbg.cal_off; c.step_dir = dbg.step_dir;
  c.calibrated = (uint8_t)(dbg.st_raw == 4);
  c.amp_hold = dbg.amp_hold; c.amp_run = dbg.amp_run; c.amp_max = dbg.amp_max;
  c.st_vmax = dbg.st_vmax; c.st_acc = dbg.st_acc; c.pos_range = (uint16_t)dbg.pos_range; c.pad = 0;
  c.temp_max = dbg.temp_max;
  c.check = cfg_sum(&c);
  flash_page_erase_write((const uint16_t *)&c, sizeof(cfg_t) / 2);
  const cfg_t *chk = (const cfg_t *)CFG_ADDR;
  int ok = (chk->magic == CFG_MAGIC && chk->check == c.check);
  dbg.cfg_status = ok ? 2 : 3;
  return ok;
}
void cfg_erase(void) {
  uint16_t z = 0;
  flash_page_erase_write(&z, 1);                                   /* invalid record -> defaults */
  dbg.cfg_status = 0;
}

/* A motor error (hall / blocked) is latched in the model: without this the ESC modes stay dead until
   power-off. Released control (no master) for half a second clears it. */
static void clear_motor_error(void) {
  static uint16_t t;
  if (dbg.err == 0 || isr_enable) { t = 0; return; }
  if (++t < 500) return;
  t = 0;
  __asm volatile ("cpsid i");
  memset(&rtDW, 0, sizeof rtDW); memset(&rtY, 0, sizeof rtY);
  BLDC_controller_initialize(rtM);
  __asm volatile ("cpsie i");
}

/* ---------------- protection of the settings ----------------
   With the motor running the ST-Link occasionally garbles a transfer: an 8-bit write to test_en once
   cleared the whole word around it, hall order included -> the motor only buzzed. So the values the
   motor depends on have a second copy here; a change that did not come from the firmware is undone. */
static int16_t ok_cal_off; static int8_t ok_step_dir; static uint8_t ok_calibrated;
static void settings_accept(void) { ok_cal_off = dbg.cal_off; ok_step_dir = dbg.step_dir; ok_calibrated = (dbg.st_raw == 4); }
static void settings_guard(void) {
  uint8_t bad = 0;
#define KEEP(f, v) do { if (dbg.f != (v)) { dbg.f = (v); bad = 1; } } while (0)
#define RANGE(f, lo, hi, def) do { if (dbg.f < (lo) || dbg.f > (hi)) { dbg.f = (def); bad = 1; } } while (0)
  KEEP(magic, 0xE5CF0300u); KEEP(hall_perm, HALL_PERM); KEEP(hall_inv, HALL_INV);
  RANGE(dir_inv, 0, 1, 0);
  KEEP(pos_sign, 1);
  RANGE(cmd_limit, 1, CMD_MAX, CMD_MAX);
  RANGE(chop_thr, 100, CHOP_THRESHOLD, CHOP_THRESHOLD);
  RANGE(adc_trig, PWM_ARR / 2, PWM_ARR - 1, ADC_TRIG_DEFAULT);
  RANGE(n_max, 1, 1000, N_MAX_RPM);
  RANGE(pos_range, 6, 600, POS_RANGE_STEPS);
  RANGE(spd_kff, 100, 2000, SPD_KFF_Q8); RANGE(spd_kp, 1, 5000, SPD_KP_Q8); RANGE(pos_kp, 1, 20000, POS_KP_Q8);
  RANGE(amp_hold, 1, 400, ST_AMP_HOLD); RANGE(amp_run, 1, 400, ST_AMP_RUN); RANGE(amp_max, 1, 600, ST_AMP_MAX);
  RANGE(st_vmax, 1, ST_VMAX_LIMIT, ST_VMAX); RANGE(st_acc, 1, 32000, ST_ACC_Q8);
  RANGE(st_kp, 1, 4000, ST_KP); RANGE(st_ki, 0, 2000, ST_KI); RANGE(st_kd, 0, 4000, ST_KD);
  RANGE(temp_max, 400, 1200, TEMP_MAX_C10);
  if (dbg.st_raw == 2 || dbg.st_raw == 3) { /* calibration runs: results are taken over when it ends */ }
  else if (ok_calibrated) {
    KEEP(cal_off, ok_cal_off); KEEP(step_dir, ok_step_dir);
    if (dbg.st_raw != 4 && dbg.st_raw != 1) { dbg.st_raw = 4; bad = 1; }   /* old calibration stays usable */
  }
  if (bad) dbg.set_fix++;
}

void motor_1ms(void) {
  static int32_t  filt;          /* setpoint * 16 */
  static int32_t  out;
  static uint16_t neutral_ms;
  const int8_t    ch = -1;       /* no servo input on this board: the monitor (test override) drives */

  settings_guard();
  clear_motor_error();
  int16_t target = 0;
  const uint8_t sig_ok = 0;

  /* arming: neutral for ARM_NEUTRAL_MS after (re)acquiring the signal */
  if (!sig_ok) {
    dbg.armed = 0; neutral_ms = 0;
  } else if (!dbg.armed) {
    neutral_ms = (target == 0) ? (uint16_t)(neutral_ms + 1u) : 0;
    if (neutral_ms >= ARM_NEUTRAL_MS) dbg.armed = 1;
  }
  if (!dbg.armed) target = 0;

  /* bench test override (only over SWD, auto-expires) */
  uint8_t test = (dbg.test_en == 0xA5 && dbg.test_ms > 0);
  if (test) { dbg.test_ms--; target = dbg.test_cmd; }
  else if (dbg.test_en == 0xA5) { dbg.test_en = 0; }

  int16_t lim = dbg.cmd_limit;
  uint8_t mode = dbg.ctrl_mode <= 3 ? dbg.ctrl_mode : 0;
  uint8_t entered = (mode != prev_mode);
  if (mode == 3 && entered && dbg.pos_range > 0) {
    /* fold whole turns so the wheel is within one revolution above "home" (never unwinds turns);
       folding by whole turns keeps the counter aligned with the hall sectors */
    int32_t hs = dbg.home / SECTOR; if (dbg.home < 0 && hs * SECTOR != dbg.home) hs--;
    __asm volatile ("cpsid i");
    int32_t q = (dbg.pos - hs) % dbg.pos_range; if (q < 0) q += dbg.pos_range;
    dbg.pos = hs + q;
    __asm volatile ("cpsie i");
  }
  if (mode == 3) {
    uint8_t enable3 = (test || (sig_ok && dbg.armed)) && !dbg.overtemp;
    prev_mode = 3;
    stepper_1ms(enable3, test, target, entered);
    st_active = 1;
    isr_cmd = 0;
    isr_enable = enable3 && !dbg.st_trip;
    dbg.hold = (dbg.st_vel == 0);
    dbg.pos_tgt = dbg.th_tgt / SECTOR;
    dbg.sig_ok = sig_ok; dbg.pwm_ch = (uint8_t)(ch < 0 ? 0xFF : ch);
    dbg.target = test ? dbg.test_cmd : target; dbg.cmd = (int16_t)st_amp; dbg.enabled = isr_enable;
    dbg.batt = (uint16_t)(batt_filt >> 8);
    return;
  }
  st_active = 0;
  if (mode != prev_mode) {             /* switching mode: no jump (position mode starts where the wheel is) */
    if (mode == 2 && dbg.pos_range > 0) {
      /* angle mode: fold the turn counter into one revolution (0..360 deg), otherwise the wheel
         would unwind every turn it made in speed mode */
      __asm volatile ("cpsid i");
      int32_t p = dbg.pos % dbg.pos_range;
      if (p < 0) p += dbg.pos_range;
      dbg.pos = p;
      __asm volatile ("cpsie i");
    }
    out = (mode == 2) ? dbg.pos : 0; filt = out << 4; i_spd = 0; i_pos = 0; dbg.hold = 0; prev_mode = mode;
  }

  /* setpoint in mode units: voltage cmd / rpm / steps.  PWM stick (+-1000) is scaled, test_cmd is raw */
  int32_t sp;
  if (mode == 1)      sp = test ? dbg.test_cmd : (int32_t)target * dbg.n_max / CMD_MAX;
  /* angle (servo / pot): 1000 us = 0 deg, 2000 us = 360 deg (pos_range steps) */
  else if (mode == 2) sp = test ? dbg.test_cmd : ((int32_t)target + CMD_MAX) * dbg.pos_range / (2 * CMD_MAX);
  else                sp = clamp32(target, -lim, lim);
  if (mode == 1) sp = clamp32(sp, -dbg.n_max, dbg.n_max);

  /* low-pass + ramp limit on the setpoint (smooth, no jumps) */
  filt += ((sp << 4) - filt) >> CMD_FILTER_SHIFT;
  int32_t f = (filt + 8) >> 4;                                     /* rounded (no 1-step bias) */
  if (f - sp >= -1 && f - sp <= 1) f = sp;                         /* settle exactly on the setpoint */
  int32_t ramp = (mode == 0) ? CMD_RAMP_PER_MS : (mode == 1 ? SPD_RAMP_RPM_PER_MS : POS_RAMP_STEPS_PER_MS);
  if (f > out + ramp) out += ramp;
  else if (f < out - ramp) out -= ramp;
  else out = f;

  uint8_t enable = (test || (sig_ok && dbg.armed)) && !dbg.overtemp;
  int32_t n = dbg.n_mot;
  int32_t u;
  if (!enable) {
    /* disabled: position mode starts from where the wheel is now (no jump when enabled) */
    /* v2 (rover): speed mode starts from the speed the wheel has: a command that finds the wheel rolling
       (the board restarted, the robot was pushed) used to brake it with everything there is */
    out = (mode == 2) ? dbg.pos : (mode == 1 ? clamp32(n, -dbg.n_max, dbg.n_max) : 0); filt = out << 4;
    i_spd = 0; i_pos = 0; dbg.hold = 0; u = 0;
    hold_pos = dbg.pos;
  } else if (mode == 0) {
    u = out;
  } else if (mode == 1) {
    dbg.rpm_tgt = (int16_t)out;
    if (out == 0 && n > -HOLD_RPM && n < HOLD_RPM) {          /* stopped: hold position (rover on a slope) */
      rover_catch(n);
      u = rover_hold();
    } else {
      dbg.hold = 0;
      u = spd_ctrl(out, n, lim);
    }
  } else {
    dbg.pos_tgt = out;
    u = pos_ctrl(out - dbg.pos, n, lim);
    dbg.hold = (out - dbg.pos >= -POS_DEADBAND && out - dbg.pos <= POS_DEADBAND);
  }

  isr_cmd = (int16_t)clamp32(u, -lim, lim);
  isr_enable = enable;

  dbg.sig_ok = sig_ok; dbg.pwm_ch = (uint8_t)(ch < 0 ? 0xFF : ch);
  dbg.target = (int16_t)clamp32(sp, -32767, 32767); dbg.cmd = isr_cmd; dbg.enabled = enable;
  dbg.batt = (uint16_t)(batt_filt >> 8);
}

void motor_init(void) {
  bldc_init();
  cfg_load();
  settings_accept();
}

void motor_crash(uint32_t pc) { dbg.crash_pc = pc; }

/* main loop: settings page */
void motor_poll(void) {
  if (dbg.cfg_cmd == 0x5A) {                     /* monitor "save": current mode = power-up mode */
    dbg.cfg_cmd = 0; cfg_save_pending = 1;
    cfg_link.boot_mode = (uint8_t)(dbg.ctrl_mode + 1u); cfg_link.boot_sub = dbg.st_sub;
  }
  if (cfg_save_pending) { cfg_save_pending = 0; cfg_save(); }
}
