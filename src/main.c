#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/i2c.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_err.h"
#include "dsps_biquad_gen.h"
#include "dsps_biquad.h"

// ==========================================================
// 1. PİNLƏR VƏ PARAMETRLƏR
// ==========================================================
#define I2C_MASTER_SDA_IO           8
#define I2C_MASTER_SCL_IO           9
#define IMU_INT1_PIN                10
#define BMI160_ADDR                 0x68

// SAĞ MATOR
#define MOTOR_RIGHT_RPWM            12
#define MOTOR_RIGHT_LPWM            13
#define MOTOR_RIGHT_EN              14

// SOL MATOR
#define MOTOR_LEFT_RPWM             15
#define MOTOR_LEFT_LPWM             16
#define MOTOR_LEFT_EN               17

#define UART_NUM                    UART_NUM_0
#define BUF_SIZE                    256
// 24 V motors on a 24 V battery: nearly the full range (10-bit PWM, 1023).
// It was 500 (~12 V) before, which left the two-wheel platform without
// headroom: breaking away on the ground alone takes up to ~410.
#define MAX_PWM_LIMIT               950

// Right motor is mounted mirrored: a positive raw PWM rolls it backward.
// Encoders are not mirrored -- both count up when their wheel rolls forward.
#define MOTOR_DIR_L   1
#define MOTOR_DIR_R  -1
#define ENC_DIR_L     1
#define ENC_DIR_R     1

// Command protocol (PC -> ESP32): 0xCC 0x34, int16 target_l, int16 target_r,
// XOR checksum. Targets are wheel speeds in encoder ticks/s, forward-positive
// on both wheels. The second sync byte was 0x33 when the payload was raw PWM;
// changing it means an old bridge and new firmware (or vice versa) simply
// never parse each other's frames, so the watchdog keeps the motors stopped.
#define RX_SYNC0  0xCC
#define RX_SYNC1  0x34
// Calibration (PC -> ESP32): 0xCC 0x35, int16 pwm_l, int16 pwm_r, XOR checksum.
// Raw PWM per wheel, forward-positive, speed loop bypassed, same 200 ms
// watchdog and MAX_PWM_LIMIT. Only a calibration tool sends it (motor_bridge
// never does); the next 0x34 frame returns to the speed loop.
#define RX_SYNC1_PWM  0x35
// Diagnostics (PC -> ESP32): 0xCC 0x36 + 5 ignored bytes (any valid checksum)
// turns on, for DEBUG_WINDOW_MS, a 0xAA 0x56 frame every control cycle with
// the speed loop's state (12 int16: target l/r, measured l/r ticks/s, output
// l/r PWM, push l/r, integral l/r, ms since the last tick l/r; XOR checksum).
// motor_bridge never asks, so normal telemetry is never interleaved with it.
#define RX_SYNC1_DEBUG  0x36
#define DEBUG_WINDOW_MS 10000

// Wheel speed loop: feedforward (deadband offset + slope) plus PI, run at
// 50 Hz with speed measured over a 100 ms window. At the robot's low speeds
// a single 5 ms IMU tick sees 0 or 1 encoder tick, so per-tick speed is pure
// quantization noise; the window is what makes the PI error meaningful.
#define CTRL_PERIOD_US       20000
#define SPEED_WINDOW         5
// Two-wheel platform (centre axle, four casters, 24 V motors), measured on
// the ground 2026-10-15 with the 0x35 calibration mode:
//   PWM that keeps a wheel rolling at 0.06-0.17 m/s: left 208-251, right
//   270-311 (the right drive is consistently ~50 PWM stiffer);
//   breaking away from standstill: 330-410, i.e. ~130 more than rolling;
//   in the air (no load) the same wheels turn from ~150.
// Feedforward = rolling friction per wheel + slope * speed, a little under
// the measured values so the integral tops up instead of overshooting.
#define PWM_KINETIC_L        215.0f
#define PWM_KINETIC_R        270.0f
// Once rolling the load is small: on the ground 0.5 m/s took only ~190-250
// PWM (2026-10-16 diagnostics), about what the wheels need in the air. So the
// feedforward is the larger of the slow-rolling friction above and the
// unloaded motor line PWM_FREE + PWM_PER_TICK_S * speed.
#define PWM_FREE             150.0f
#define PWM_PER_TICK_S       0.4f   // per tick/s at 148 ticks/turn (0.8 at 74)
// Break-away: static friction needs more than rolling. While a wheel told to
// move gets no encoder tick for STICK_TICKS of its expected tick interval
// (at least STICK_MIN_S), a push rises at STICTION_RATE up to STICTION_MAX;
// the first tick in the commanded direction drops it at STICTION_FADE, so
// the extra force doesn't carry on into a jump once it rolls. Breaking away
// takes ~130-180 more than rolling: a 300 push fading at 1500/s threw the
// robot to 1.6 m/s for a 0.15 m/s target (2026-10-16).
#define STICK_MIN_S          0.15f
#define STICK_TICKS          4.0f   // 4x edges are unevenly spaced: allow more
#define STICTION_RATE        600.0f
#define STICTION_MAX         180.0f
#define STICTION_FADE        6000.0f
// Overspeed guard: a wheel running faster than OVERSPEED_FACTOR times its
// target plus OVERSPEED_MARGIN gets no drive at all until it slows down, so
// no break-away or wound-up integral can ever turn into a lurch.
#define OVERSPEED_FACTOR     1.5f
#define OVERSPEED_MARGIN     30.0f
// Asymmetric integral: it grows fast while the wheel falls behind (or it would
// stop, and restarting takes ~130 PWM more) and shrinks slowly once ahead (or
// it drops back under rolling friction). Chosen by simulating the measured
// friction with the feedforward 15 % off either way: no stalls from 0.06 to
// 1.39 m/s, speed within +15 % at 0.06-0.08 m/s and +4 % from 0.3 m/s.
// Gains per tick/s (148 ticks/turn). The integral only works within
// INTEGRAL_BAND_FRAC * target + INTEGRAL_BAND of the target: while the speed
// still lags a rising set-point it would wind up (it did, to its limit) and
// then carry the robot to 0.5 m/s for a 0.3 m/s target.
// The PWM a wheel needs on the ground is nearly the same from 0.06 to 0.5 m/s
// (friction falling with speed cancels the motor's rising back-EMF), so speed
// hangs on small PWM differences: a firm proportional term holds it, a slow
// and small integral only trims.
#define SPEED_KP             2.0f
#define SPEED_KI_UP          3.0f
#define SPEED_KI_DOWN        3.0f
#define INTEGRAL_BAND_FRAC   0.3f
#define INTEGRAL_BAND        20.0f
#define INTEGRAL_LIMIT_PWM   60.0f
// The feedforward is set for loaded rolling: lighter loads (a slope down,
// wheels in the air) need the integral to pull well below it.
#define INTEGRAL_BACKOFF_PWM 60.0f

#define GYRO_RAW_TO_RAD_S    0.001064225f
#define ACCEL_RAW_TO_G       0.00006103515f
#define RAD_TO_DEG_MUL_10    572.957795f
#define RAD_TO_DEG_MUL_100   5729.57795f

static const char *TAG = "imu";

static TaskHandle_t imu_task_handle = NULL;
static volatile uint32_t debug_until_ms = 0;   // diagnostics frames until this uptime

typedef struct {
    uint8_t data[29];
} tx_packet_t;
static QueueHandle_t tx_queue;

// Written by rx_task, read by imu_task: the pair must change together, or the
// loop could run one cycle with a new left target and an old right one.
static portMUX_TYPE cmd_mux = portMUX_INITIALIZER_UNLOCKED;
static int16_t cmd_tgt_l = 0;
static int16_t cmd_tgt_r = 0;
static bool cmd_raw = false;      // true: cmd_pwm_* drive the motors directly
static int16_t cmd_pwm_l = 0;
static int16_t cmd_pwm_r = 0;
static uint32_t last_rx_ticks = 0;

static float bq_coeffs[5];
static float bq_w_ax[2] = {0}, bq_w_ay[2] = {0}, bq_w_az[2] = {0};
static float roll_est = 0, roll_bias = 0, pitch_est = 0, pitch_bias = 0, yaw_est = 0;
static float P_roll[2][2] = {{1,0},{0,1}}, P_pitch[2][2] = {{1,0},{0,1}};
static bool kf_seeded = false;

// ==========================================================
// 2. BMI160 VƏ KF FUNKSİYALARI
// ==========================================================
esp_err_t bmi160_read_regs(uint8_t reg, uint8_t *data, size_t len) {
    return i2c_master_write_read_device(I2C_NUM_0, BMI160_ADDR, &reg, 1, data, len, 1000 / portTICK_PERIOD_MS);
}
esp_err_t bmi160_write_reg(uint8_t reg, uint8_t data) {
    uint8_t write_buf[2] = {reg, data};
    return i2c_master_write_to_device(I2C_NUM_0, BMI160_ADDR, write_buf, 2, 1000 / portTICK_PERIOD_MS);
}
static void IRAM_ATTR bmi160_drdy_isr(void* arg) {
    if (imu_task_handle) {
        BaseType_t xWoken = pdFALSE; vTaskNotifyGiveFromISR(imu_task_handle, &xWoken);
        if (xWoken) { portYIELD_FROM_ISR(); }
    }
}
static void kf_predict(float *angle, float *bias, float P[2][2], float gyro, float dt) {
    *angle += (gyro - *bias) * dt;
    float P00 = P[0][0] - dt * (P[1][0] + P[0][1]) + dt * dt * P[1][1] + 0.001f;
    P[0][0] = P00; P[0][1] -= dt * P[1][1]; P[1][0] -= dt * P[1][1]; P[1][1] += 0.003f;
}
static void kf_update(float *angle, float *bias, float P[2][2], float meas, float R) {
    float y = meas - *angle, S = P[0][0] + R, K0 = P[0][0] / S, K1 = P[1][0] / S;
    *angle += K0 * y; *bias += K1 * y;
    float P00 = (1.0f - K0) * P[0][0], P01 = (1.0f - K0) * P[0][1];
    P[1][0] -= K1 * P[0][0]; P[1][1] -= K1 * P[0][1];
    P[0][0] = P00; P[0][1] = P01;
}

// ==========================================================
// 3. ENKODER FUNKSİYALARI
// ==========================================================
static pcnt_unit_handle_t enc_l_unit, enc_r_unit;

// The hardware counter resets to 0 when it hits a limit; accum_count plus
// watch points on both limits make the driver fold those resets into a
// continuous 32-bit count instead of a sudden jump.
// Full (4x) quadrature: both edges of both channels, 148/146 counts per wheel
// turn instead of 74/73 (A's edges only). Rolling forward A leads B:
//   channel 1 counts A's edges, B gives the direction (A rises with B low);
//   channel 2 counts B's edges, A gives the direction (B rises with A high).
// Each edge of either line is +1 forward and -1 backward.
static void encoder_unit_init(pcnt_unit_handle_t *unit, int a_gpio, int b_gpio) {
    pcnt_unit_config_t cfg = {.low_limit = -32768, .high_limit = 32767, .flags.accum_count = 1};
    pcnt_glitch_filter_config_t filt = {.max_glitch_ns = 1000};

    pcnt_new_unit(&cfg, unit); pcnt_unit_set_glitch_filter(*unit, &filt);
    pcnt_chan_config_t ch_a = {.edge_gpio_num = a_gpio, .level_gpio_num = b_gpio};
    pcnt_channel_handle_t cha; pcnt_new_channel(*unit, &ch_a, &cha);
    pcnt_channel_set_edge_action(cha, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(cha, PCNT_CHANNEL_LEVEL_ACTION_INVERSE, PCNT_CHANNEL_LEVEL_ACTION_KEEP);
    pcnt_chan_config_t ch_b = {.edge_gpio_num = b_gpio, .level_gpio_num = a_gpio};
    pcnt_channel_handle_t chb; pcnt_new_channel(*unit, &ch_b, &chb);
    pcnt_channel_set_edge_action(chb, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(chb, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_unit_add_watch_point(*unit, cfg.high_limit);
    pcnt_unit_add_watch_point(*unit, cfg.low_limit);
    pcnt_unit_enable(*unit); pcnt_unit_clear_count(*unit); pcnt_unit_start(*unit);
}

static void encoder_init(void) {
    encoder_unit_init(&enc_l_unit, 4, 5);
    encoder_unit_init(&enc_r_unit, 6, 7);
}

static void encoder_read(int32_t *l_tot, int32_t *r_tot) {
    int raw_l = 0, raw_r = 0;
    pcnt_unit_get_count(enc_l_unit, &raw_l);
    pcnt_unit_get_count(enc_r_unit, &raw_r);
    *l_tot = raw_l * ENC_DIR_L;
    *r_tot = raw_r * ENC_DIR_R;
}

#define HIST_LEN (SPEED_WINDOW + 1)
static int32_t hist_l[HIST_LEN], hist_r[HIST_LEN];
static uint64_t hist_t[HIST_LEN];
static int hist_head = 0, hist_count = 0;

static void speed_update(int32_t tot_l, int32_t tot_r, uint64_t t_us, float *spd_l, float *spd_r) {
    int newest = hist_head;
    hist_l[newest] = tot_l; hist_r[newest] = tot_r; hist_t[newest] = t_us;
    hist_head = (hist_head + 1) % HIST_LEN;
    if (hist_count < HIST_LEN) { hist_count++; }
    int oldest = (hist_count < HIST_LEN) ? 0 : hist_head;

    float span = (float)(hist_t[newest] - hist_t[oldest]) * 1e-6f;
    if (hist_count < 2 || span <= 0.0f) { *spd_l = 0.0f; *spd_r = 0.0f; return; }
    *spd_l = (float)(hist_l[newest] - hist_l[oldest]) / span;
    *spd_r = (float)(hist_r[newest] - hist_r[oldest]) / span;
}

static void motor_set(int ch_f, int ch_b, int32_t speed) {
    if (speed > MAX_PWM_LIMIT) { speed = MAX_PWM_LIMIT; }
    else if (speed < -MAX_PWM_LIMIT) { speed = -MAX_PWM_LIMIT; }

    if (speed > 0) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, ch_f, speed); ledc_set_duty(LEDC_LOW_SPEED_MODE, ch_b, 0);
    } else {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, ch_f, 0); ledc_set_duty(LEDC_LOW_SPEED_MODE, ch_b, -speed);
    }
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch_f); ledc_update_duty(LEDC_LOW_SPEED_MODE, ch_b);
}

typedef struct {
    float kinetic;        // PWM that keeps this wheel rolling (PWM_KINETIC_*)
    float integral;
    float boost;          // break-away push, PWM
    float since_tick_s;   // time since the last encoder tick in the commanded direction
    int32_t last_count;
    int16_t last_target;
} wheel_ctrl_t;

static wheel_ctrl_t ctrl_l = {.kinetic = PWM_KINETIC_L}, ctrl_r = {.kinetic = PWM_KINETIC_R};

// Returns PWM in the wheel's forward-positive sense; the caller applies
// MOTOR_DIR. target and measured are both ticks/s, forward-positive; count
// is the wheel's encoder total (forward-positive).
static float wheel_ctrl_update(wheel_ctrl_t *c, int16_t target, float measured,
                               int32_t count, float dt) {
    int32_t moved = count - c->last_count;
    c->last_count = count;
    bool reversed = (c->last_target != 0) && ((target > 0) != (c->last_target > 0));
    if (target == 0 || reversed) {
        c->integral = 0.0f;
        c->boost = 0.0f;
        c->since_tick_s = 0.0f;
    }
    c->last_target = target;
    if (target == 0) { return 0.0f; }

    float sign = (target > 0) ? 1.0f : -1.0f;
    float err = (float)target - measured;

    // Static friction: no tick in the commanded direction for a few expected
    // tick intervals means the wheel is stuck, not just slow.
    if ((float)moved * sign > 0.0f) {
        c->since_tick_s = 0.0f;
    } else {
        c->since_tick_s += dt;
    }
    float stuck_after = fmaxf(STICK_MIN_S, STICK_TICKS / fabsf((float)target));
    bool stuck = c->since_tick_s > stuck_after;
    if (stuck) {
        c->boost = fminf(STICTION_MAX, c->boost + STICTION_RATE * dt);
    } else {
        c->boost = fmaxf(0.0f, c->boost - STICTION_FADE * dt);
    }

    float ff = fmaxf(c->kinetic, PWM_FREE + PWM_PER_TICK_S * fabsf((float)target));
    float out = sign * (ff + c->boost) + SPEED_KP * err + c->integral;

    bool saturated = (fabsf(out) >= (float)MAX_PWM_LIMIT) && ((out > 0.0f) == (err > 0.0f));
    // Not while stuck: breaking away is the push's job. An integral wound up
    // during a 0.5 s stick (it reached its limit) added to the push at
    // break-away and ran the robot at 0.5 m/s for a 0.15 m/s target
    // (2026-10-16 ground test).
    bool near = fabsf(err) < INTEGRAL_BAND_FRAC * fabsf((float)target) + INTEGRAL_BAND;
    if (!saturated && !stuck && near) {
        c->integral += ((err * sign > 0.0f) ? SPEED_KI_UP : SPEED_KI_DOWN) * err * dt;
        // Measured along the commanded direction. Friction is handled by the
        // feedforward and the break-away push, so the integral only trims;
        // it is limited, never dumped (dumping it on the first overshoot made
        // the wheels stick-slip under the full weight on two motors).
        float i_dir = c->integral * sign;
        if (i_dir > INTEGRAL_LIMIT_PWM) { i_dir = INTEGRAL_LIMIT_PWM; }
        else if (i_dir < -INTEGRAL_BACKOFF_PWM) { i_dir = -INTEGRAL_BACKOFF_PWM; }
        c->integral = i_dir * sign;
    }

    if (out > MAX_PWM_LIMIT) { out = MAX_PWM_LIMIT; }
    else if (out < -MAX_PWM_LIMIT) { out = -MAX_PWM_LIMIT; }
    // Overshoot is corrected by coasting, not by driving the motor backward.
    if (out * sign < 0.0f) { out = 0.0f; }
    if (measured * sign > OVERSPEED_FACTOR * fabsf((float)target) + OVERSPEED_MARGIN) {
        c->boost = 0.0f;
        out = 0.0f;
    }
    return out;
}

// ==========================================================
// 4. TASKLAR (RX, TX, IMU)
// ==========================================================
void rx_task(void *arg) {
    uint8_t b;
    uint8_t payload[5];

    taskENTER_CRITICAL(&cmd_mux);
    last_rx_ticks = xTaskGetTickCount();
    taskEXIT_CRITICAL(&cmd_mux);

    while (1) {
        if (uart_read_bytes(UART_NUM, &b, 1, portMAX_DELAY) == 1 && b == RX_SYNC0) {
            if (uart_read_bytes(UART_NUM, &b, 1, portMAX_DELAY) == 1
                    && (b == RX_SYNC1 || b == RX_SYNC1_PWM || b == RX_SYNC1_DEBUG)) {
                bool raw = (b == RX_SYNC1_PWM);
                bool debug = (b == RX_SYNC1_DEBUG);
                if (uart_read_bytes(UART_NUM, payload, 5, pdMS_TO_TICKS(10)) == 5) {

                    uint8_t chk = payload[0] ^ payload[1] ^ payload[2] ^ payload[3];

                    if (chk == payload[4] && debug) {
                        debug_until_ms = (uint32_t)(esp_timer_get_time() / 1000) + DEBUG_WINDOW_MS;
                    } else if (chk == payload[4]) {
                        int16_t l = (int16_t)((payload[1] << 8) | payload[0]);
                        int16_t r = (int16_t)((payload[3] << 8) | payload[2]);
                        taskENTER_CRITICAL(&cmd_mux);
                        cmd_raw = raw;
                        if (raw) {
                            cmd_pwm_l = l;
                            cmd_pwm_r = r;
                            cmd_tgt_l = 0;
                            cmd_tgt_r = 0;
                        } else {
                            cmd_tgt_l = l;
                            cmd_tgt_r = r;
                            cmd_pwm_l = 0;
                            cmd_pwm_r = 0;
                        }
                        last_rx_ticks = xTaskGetTickCount();
                        taskEXIT_CRITICAL(&cmd_mux);
                    }
                }
            }
        }
    }
}

void tx_task(void *arg) {
    tx_packet_t pkt;
    while (1) {
        if (xQueueReceive(tx_queue, &pkt, portMAX_DELAY)) {
            uart_write_bytes(UART_NUM, pkt.data, 29);
        }
    }
}

void imu_task(void *arg) {
    uint8_t buf[12];
    float g_bias[3] = {0.0f, 0.0f, 0.0f};
    dsps_biquad_gen_lpf_f32(bq_coeffs, 0.1f, 0.707f);

    vTaskDelay(pdMS_TO_TICKS(100));

    // A full-address-range I2C scan (START+addr+STOP per address) is what
    // actually got the BMI160 to respond during hardware bring-up: without
    // it, every read/write attempt failed regardless of how long we waited
    // or retried (tested up to 10s). The scan's repeated START/STOP
    // sequence is a standard I2C bus-recovery pattern -- the bus was wedged
    // (SDA/SCL stuck from an earlier incomplete transaction across a
    // reset), not underpowered or misconfigured. Keep this unconditional.
    for (uint8_t addr = 1; addr < 0x78; addr++) {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_stop(cmd);
        i2c_master_cmd_begin(I2C_NUM_0, cmd, pdMS_TO_TICKS(50));
        i2c_cmd_link_delete(cmd);
    }

    // Soft reset into a known state, then wait for the sensor to reboot.
    bmi160_write_reg(0x7E, 0xB6);
    vTaskDelay(pdMS_TO_TICKS(100));

    uint8_t chip_id = 0; esp_err_t chip_id_err = ESP_FAIL;
    for (int i = 0; i < 20 && chip_id_err != ESP_OK; i++) {
        chip_id_err = bmi160_read_regs(0x00, &chip_id, 1);
        if (chip_id_err != ESP_OK) { vTaskDelay(pdMS_TO_TICKS(20)); }
    }
    if (chip_id_err == ESP_OK) {
        ESP_LOGI(TAG, "CHIP_ID=0x%02X (%s)", chip_id, chip_id == 0xD1 ? "BMI160 OK" : "BEKLENEN 0xD1 DEGIL!");
    } else {
        ESP_LOGE(TAG, "CHIP_ID okunamadi: %s", esp_err_to_name(chip_id_err));
    }

    uint8_t pmu = 0;
    if (bmi160_read_regs(0x03, &pmu, 1) == ESP_OK) {
        ESP_LOGI(TAG, "PMU_STATUS(reset sonrasi)=0x%02X", pmu);
    } else {
        ESP_LOGW(TAG, "PMU_STATUS okunamadi");
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    // Configure ranges/ODR while the sensor is still in suspend (its
    // power-on state after reset) -- the datasheet requires suspend before
    // changing these registers.
    bmi160_write_reg(0x41, 0x03); // ACC_RANGE = ±2g
    bmi160_write_reg(0x40, 0x09); // ACC_CONF  = 200 Hz ODR
    bmi160_write_reg(0x43, 0x00); // GYR_RANGE = ±2000 dps
    bmi160_write_reg(0x42, 0x09); // GYR_CONF  = 200 Hz ODR

    // Mode-set writes are retried until the I2C transaction itself
    // succeeds, so a transient failure in this same post-boot window can't
    // silently leave the sensor stuck in its power-on suspend mode.
    esp_err_t werr;
    werr = ESP_FAIL; for (int i = 0; i < 20 && werr != ESP_OK; i++) { werr = bmi160_write_reg(0x7E, 0x11); if (werr != ESP_OK) vTaskDelay(pdMS_TO_TICKS(10)); }
    vTaskDelay(pdMS_TO_TICKS(10));
    werr = ESP_FAIL; for (int i = 0; i < 20 && werr != ESP_OK; i++) { werr = bmi160_write_reg(0x7E, 0x15); if (werr != ESP_OK) vTaskDelay(pdMS_TO_TICKS(10)); }
    vTaskDelay(pdMS_TO_TICKS(100));

    pmu = 0;
    if (bmi160_read_regs(0x03, &pmu, 1) == ESP_OK) {
        ESP_LOGI(TAG, "PMU_STATUS(normal mod sonrasi)=0x%02X", pmu);
    }

    // Data-ready interrupt -> INT1, push-pull, active-high. This matches the
    // ESP32 side (pull-down + POSEDGE) set up in app_main().
    bmi160_write_reg(0x50, 0x00); // INT_EN_0  = hepsi kapali
    bmi160_write_reg(0x51, 0x10); // INT_EN_1  = data-ready (bit4)
    bmi160_write_reg(0x52, 0x00); // INT_EN_2  = hepsi kapali
    bmi160_write_reg(0x56, 0x80); // INT_MAP_1 = data-ready -> INT1 (bit7)
    bmi160_write_reg(0x53, 0x0C); // INT_OUT_CTRL = INT1 output, push-pull, active-high

    for (int i = 0; i < 100; i++) {
        if (bmi160_read_regs(0x0C, buf, 6) == ESP_OK) {
            g_bias[0] += (float)((int16_t)((buf[1] << 8) | buf[0])) * GYRO_RAW_TO_RAD_S;
            g_bias[1] += (float)((int16_t)((buf[3] << 8) | buf[2])) * GYRO_RAW_TO_RAD_S;
            g_bias[2] += (float)((int16_t)((buf[5] << 8) | buf[4])) * GYRO_RAW_TO_RAD_S;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    g_bias[0] *= 0.01f; g_bias[1] *= 0.01f; g_bias[2] *= 0.01f;
    ESP_LOGI(TAG, "gyro bias=%.4f %.4f %.4f rad/s", g_bias[0], g_bias[1], g_bias[2]);

    float gx = 0.0f, gy = 0.0f, gz = 0.0f, ax = 0.0f, ay = 0.0f, az = 0.0f;
    uint64_t last_t = esp_timer_get_time();
    uint32_t read_err_cnt = 0;
    uint64_t last_err_log_us = 0;

    tx_packet_t pkt;
    pkt.data[0] = 0xAA;
    pkt.data[1] = 0x55;

    uint64_t last_ctrl_t = last_t;
    float spd_l = 0.0f, spd_r = 0.0f;
    bool stationary = true;

    // UART0 carries both the console and the binary telemetry; from here on
    // a log line would land in the middle of a frame.
    esp_log_level_set("*", ESP_LOG_NONE);

    while (1) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        uint64_t curr_t = esp_timer_get_time();
        float dt = (curr_t - last_t) * 1e-6f;
        last_t = curr_t;

        if (dt > 0.05f) { dt = 0.05f; }

        esp_err_t rd = bmi160_read_regs(0x0C, buf, 12);
        if (rd == ESP_OK) {
            if (read_err_cnt) {
                ESP_LOGW(TAG, "I2C okuma duzeldi (%u hata sonrasi)", read_err_cnt);
                read_err_cnt = 0;
            }
            gx = ((float)((int16_t)((buf[1]<<8)|buf[0])) * GYRO_RAW_TO_RAD_S) - g_bias[0];
            gy = ((float)((int16_t)((buf[3]<<8)|buf[2])) * GYRO_RAW_TO_RAD_S) - g_bias[1];
            gz = ((float)((int16_t)((buf[5]<<8)|buf[4])) * GYRO_RAW_TO_RAD_S) - g_bias[2];

            float ax_r = (float)((int16_t)((buf[7]<<8)|buf[6])) * ACCEL_RAW_TO_G;
            float ay_r = (float)((int16_t)((buf[9]<<8)|buf[8])) * ACCEL_RAW_TO_G;
            float az_r = (float)((int16_t)((buf[11]<<8)|buf[10])) * ACCEL_RAW_TO_G;

            dsps_biquad_f32(&ax_r, &ax, 1, bq_coeffs, bq_w_ax);
            dsps_biquad_f32(&ay_r, &ay, 1, bq_coeffs, bq_w_ay);
            dsps_biquad_f32(&az_r, &az, 1, bq_coeffs, bq_w_az);

            if (!kf_seeded) { roll_est = atan2f(ay, az); pitch_est = atan2f(-ax, sqrtf(ay*ay+az*az)); kf_seeded = true; }
            float R = 0.03f * (1.0f + 100.0f * fabsf(sqrtf(ax*ax+ay*ay+az*az) - 1.0f));
            kf_predict(&roll_est, &roll_bias, P_roll, gx, dt); kf_predict(&pitch_est, &pitch_bias, P_pitch, gy, dt);
            kf_update(&roll_est, &roll_bias, P_roll, atan2f(ay, az), R); kf_update(&pitch_est, &pitch_bias, P_pitch, atan2f(-ax, sqrtf(ay*ay+az*az)), R);
            yaw_est += gz * dt;
            if (yaw_est > (float)M_PI) { yaw_est -= 2.0f * (float)M_PI; } else if (yaw_est < -(float)M_PI) { yaw_est += 2.0f * (float)M_PI; }
        } else {
            read_err_cnt++;
            if ((curr_t - last_err_log_us) > 1000000ULL) {
                ESP_LOGE(TAG, "I2C okuma hatasi #%u: %s", read_err_cnt, esp_err_to_name(rd));
                last_err_log_us = curr_t;
            }
        }

        int32_t enc_l = 0, enc_r = 0;
        encoder_read(&enc_l, &enc_r);

        if (curr_t - last_ctrl_t >= CTRL_PERIOD_US) {
            float ctrl_dt = (curr_t - last_ctrl_t) * 1e-6f;
            last_ctrl_t = curr_t;
            speed_update(enc_l, enc_r, curr_t, &spd_l, &spd_r);

            taskENTER_CRITICAL(&cmd_mux);
            if ((xTaskGetTickCount() - last_rx_ticks) * portTICK_PERIOD_MS > 200) {
                cmd_tgt_l = 0;
                cmd_tgt_r = 0;
                cmd_pwm_l = 0;
                cmd_pwm_r = 0;
            }
            int16_t tgt_l = cmd_tgt_l;
            int16_t tgt_r = cmd_tgt_r;
            bool raw = cmd_raw;
            int16_t pwm_l = cmd_pwm_l;
            int16_t pwm_r = cmd_pwm_r;
            taskEXIT_CRITICAL(&cmd_mux);

            bool idle = raw ? (pwm_l == 0 && pwm_r == 0) : (tgt_l == 0 && tgt_r == 0);
            stationary = (idle && fabsf(spd_l) < 10.0f && fabsf(spd_r) < 10.0f);

            float out_l, out_r;
            if (raw) {
                // Calibration: the PC sets the PWM; the speed loop starts afresh after.
                ctrl_l.integral = 0.0f; ctrl_l.boost = 0.0f; ctrl_l.since_tick_s = 0.0f;
                ctrl_l.last_target = 0; ctrl_l.last_count = enc_l;
                ctrl_r.integral = 0.0f; ctrl_r.boost = 0.0f; ctrl_r.since_tick_s = 0.0f;
                ctrl_r.last_target = 0; ctrl_r.last_count = enc_r;
                out_l = fmaxf(-(float)MAX_PWM_LIMIT, fminf((float)MAX_PWM_LIMIT, (float)pwm_l));
                out_r = fmaxf(-(float)MAX_PWM_LIMIT, fminf((float)MAX_PWM_LIMIT, (float)pwm_r));
            } else {
                out_l = wheel_ctrl_update(&ctrl_l, tgt_l, spd_l, enc_l, ctrl_dt);
                out_r = wheel_ctrl_update(&ctrl_r, tgt_r, spd_r, enc_r, ctrl_dt);
            }
            motor_set(LEDC_CHANNEL_0, LEDC_CHANNEL_1, (int32_t)out_r * MOTOR_DIR_R); // SAĞ (Ch 0,1)
            motor_set(LEDC_CHANNEL_2, LEDC_CHANNEL_3, (int32_t)out_l * MOTOR_DIR_L); // SOL (Ch 2,3)

            if ((uint32_t)(curr_t / 1000) < debug_until_ms) {
                tx_packet_t dbg;
                int16_t f[12] = {
                    tgt_l, tgt_r, (int16_t)spd_l, (int16_t)spd_r, (int16_t)out_l, (int16_t)out_r,
                    (int16_t)ctrl_l.boost, (int16_t)ctrl_r.boost,
                    (int16_t)ctrl_l.integral, (int16_t)ctrl_r.integral,
                    (int16_t)fminf(30000.0f, ctrl_l.since_tick_s * 1000.0f),
                    (int16_t)fminf(30000.0f, ctrl_r.since_tick_s * 1000.0f)};
                dbg.data[0] = 0xAA; dbg.data[1] = 0x56;
                memcpy(&dbg.data[2], f, sizeof(f));
                dbg.data[26] = 0; dbg.data[27] = 0;
                uint8_t dchk = 0;
                for (int i = 2; i < 28; i++) { dchk ^= dbg.data[i]; }
                dbg.data[28] = dchk;
                xQueueSend(tx_queue, &dbg, 0);
            }
        }

        if (stationary) {
            g_bias[2] += 0.002f * gz;
        }

        int16_t ax_send = (int16_t)(ax * 1000.0f); int16_t ay_send = (int16_t)(ay * 1000.0f); int16_t az_send = (int16_t)(az * 1000.0f);
        int16_t gx_send = (int16_t)(gx * RAD_TO_DEG_MUL_10); int16_t gy_send = (int16_t)(gy * RAD_TO_DEG_MUL_10); int16_t gz_send = (int16_t)(gz * RAD_TO_DEG_MUL_10);
        int16_t roll_send = (int16_t)(roll_est * RAD_TO_DEG_MUL_100); int16_t pitch_send = (int16_t)(pitch_est * RAD_TO_DEG_MUL_100); int16_t yaw_send = (int16_t)(yaw_est * RAD_TO_DEG_MUL_100);

        memcpy(&pkt.data[2], &ax_send, 2); memcpy(&pkt.data[4], &ay_send, 2); memcpy(&pkt.data[6], &az_send, 2);
        memcpy(&pkt.data[8], &gx_send, 2); memcpy(&pkt.data[10], &gy_send, 2); memcpy(&pkt.data[12], &gz_send, 2);
        memcpy(&pkt.data[14], &roll_send, 2); memcpy(&pkt.data[16], &pitch_send, 2); memcpy(&pkt.data[18], &yaw_send, 2);
        memcpy(&pkt.data[20], &enc_l, 4); memcpy(&pkt.data[24], &enc_r, 4);

        uint8_t chk = 0;
        for(int i = 2; i < 28; i++) {
            chk ^= pkt.data[i];
        }
        pkt.data[28] = chk;

        xQueueSend(tx_queue, &pkt, 0);
    }
}

// ==========================================================
// 5. ƏSAS SETUP (MAIN)
// ==========================================================
void app_main(void) {
    uart_config_t uart_cfg = { .baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE };
    uart_param_config(UART_NUM, &uart_cfg); uart_driver_install(UART_NUM, BUF_SIZE * 2, BUF_SIZE * 2, 0, NULL, 0);

    i2c_config_t conf = { .mode = I2C_MODE_MASTER, .sda_io_num = I2C_MASTER_SDA_IO, .scl_io_num = I2C_MASTER_SCL_IO, .sda_pullup_en = 1, .scl_pullup_en = 1, .master.clk_speed = 100000 };
    i2c_param_config(I2C_NUM_0, &conf); i2c_driver_install(I2C_NUM_0, conf.mode, 0, 0, 0);

    gpio_config_t io_conf = { .pin_bit_mask = (1ULL << IMU_INT1_PIN), .mode = GPIO_MODE_INPUT, .pull_down_en = 1, .intr_type = GPIO_INTR_POSEDGE };
    gpio_config(&io_conf); gpio_install_isr_service(0); gpio_isr_handler_add(IMU_INT1_PIN, bmi160_drdy_isr, NULL);

    encoder_init();
    ledc_timer_config_t t_cfg = { .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_10_BIT, .timer_num = LEDC_TIMER_0, .freq_hz = 20000, .clk_cfg = LEDC_AUTO_CLK };
    ledc_timer_config(&t_cfg);

    ledc_channel_config_t ch_confs[4] = {
        {.gpio_num = MOTOR_RIGHT_RPWM,  .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_0, .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0},
        {.gpio_num = MOTOR_RIGHT_LPWM,  .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_1, .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0},
        {.gpio_num = MOTOR_LEFT_RPWM,   .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_2, .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0},
        {.gpio_num = MOTOR_LEFT_LPWM,   .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_3, .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0}
    };
    for (int i = 0; i < 4; i++) ledc_channel_config(&ch_confs[i]);

    gpio_set_direction(MOTOR_RIGHT_EN, GPIO_MODE_OUTPUT); gpio_set_level(MOTOR_RIGHT_EN, 1);
    gpio_set_direction(MOTOR_LEFT_EN, GPIO_MODE_OUTPUT);  gpio_set_level(MOTOR_LEFT_EN, 1);

    tx_queue = xQueueCreate(10, sizeof(tx_packet_t));

    xTaskCreatePinnedToCore(rx_task, "uart_rx", 4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(tx_task, "uart_tx", 4096, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(imu_task, "imu_core", 8192, NULL, 6, &imu_task_handle, 1);
}
