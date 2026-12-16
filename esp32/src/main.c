// Rover motor board (ESP32-S3): the robot's two hub motors through a hoverboard
// main board (UART), BMI160 IMU, serial link to the PC (motor_bridge).
//
// v7.0 (2026-12-16): the BTS7960 drivers and the wheel encoders are gone. The
//   hoverboard board (board/ in this project) turns the hub motors, closes
//   their speed loops and measures the way with their hall sensors; the ESP32
//   tells it the speeds 50 times a second over three wires:
//     GPIO18 (RX) <- board PA2 (TX),  GPIO21 (TX) -> board PA3 (RX),  GND - GND.
//     3.3 V signals only. The red 12-15 V wire of that plug stays unconnected.
//   What is decided here (hover_drive.c): acceleration limits, odometry that
//   survives a restart of the board, drive faults. If this link is lost the
//   board brakes by itself after 150 ms.
// The IMU part and the PC protocol are those of v6.4 (2026-11-25).
//
// Serial protocol to the PC, 115200 8N1 on UART0 (the ROM bootloader prints there too
// for a moment at reset):
// PC -> ESP32, 7 bytes: 0xCC, type, int16 a, int16 b (little-endian), XOR of the 4 payload bytes
//   0x34  wheel speed targets in ticks/s, forward-positive (drive frame): a = left, b = right.
//         One tick is 0.1 mm of rolling: ticks_per_rev is the wheel's circumference in 0.1 mm (5184).
//   0x35  calibration: raw voltage per wheel, +-1000 = the battery (at most 300 is given)
//   0x36  diagnostics frames on for DEBUG_WINDOW_MS (payload ignored, checksum must be valid)
//   A 0x34/0x35 frame must arrive at least every CMD_TIMEOUT_MS or both wheels stop.
// ESP32 -> PC, 29 bytes: 0xAA, type, 26 data bytes, XOR of the 26 data bytes
//   0x55  telemetry, 100 Hz: int16 accel x/y/z (mg), gyro x/y/z (0.1 deg/s), roll/pitch/yaw
//         (0.01 deg), int32 odometry left/right (0.1 mm, forward-positive)
//   0x56  diagnostics, 50 Hz while on: see control_task
//   0x57  status, 10 Hz: see send_status()
//   0x59  hoverboard board, 2 Hz: see send_board()
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/i2c.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "dsps_biquad_gen.h"
#include "dsps_biquad.h"
#include "hover_link.h"
#include "hover_drive.h"

// ==========================================================
// 1. PİNLƏR VƏ PARAMETRLƏR
// ==========================================================
#define I2C_MASTER_SDA_IO           8
#define I2C_MASTER_SCL_IO           9
#define IMU_INT1_PIN                10
#define BMI160_ADDR                 0x68

#define HOVER_UART                  UART_NUM_1
#define HOVER_RX_PIN                18      // <- board PA2
#define HOVER_TX_PIN                21      // -> board PA3

#define UART_NUM                    UART_NUM_0
#define BUF_SIZE                    256

#define RX_SYNC0             0xCC
#define RX_SYNC1             0x34
#define RX_SYNC1_PWM         0x35
#define RX_SYNC1_DEBUG       0x36
#define DEBUG_WINDOW_MS      10000

#define CTRL_PERIOD_US       20000   // 50 Hz: commands to the board
#define TELEMETRY_PERIOD_US  10000
#define CTRL_GAP_FAULT_US    100000  // control loop silent this long: fault (the board brakes by itself at 150 ms)
#define CMD_TIMEOUT_MS       200
#define STATUS_EVERY         5       // control cycles per status frame: 10 Hz
#define BOARD_EVERY          25      // control cycles per board frame (0x59): 2 Hz
#define TWDT_TIMEOUT_MS      2000    // a task hung this long: reboot (motors off)
#define I2C_TIMEOUT_MS       20      // FreeRTOS tick is 10 ms: at least one whole tick
#define IMU_REINIT_FAILS     100     // consecutive failed reads (~1 s): re-initialise the IMU
#define IMU_FRESH_US         50000   // older gyro data is not used for the turn check

#define GYRO_RAW_TO_RAD_S    0.001064225f
#define ACCEL_RAW_TO_G       0.00006103515f
#define RAD_TO_DEG_MUL_10    572.957795f
#define RAD_TO_DEG_MUL_100   5729.57795f

// Status flags (0x57 byte 7, 0x56 byte 27)
#define FLAG_IMU_OK          0x01
#define FLAG_DRIVERS_ON      0x02
#define FLAG_RAW_MODE        0x04
#define FLAG_CMD_TIMEOUT     0x08
#define FLAG_DEBUG_ON        0x10

typedef struct {
    uint8_t data[29];
} tx_packet_t;
static QueueHandle_t tx_queue;

static TaskHandle_t imu_task_handle, control_task_handle, telemetry_task_handle;

// Commands: written by rx_task, read by control_task. The pair must change
// together, or the loop could run one cycle with a new left target and an old right one.
static portMUX_TYPE cmd_mux = portMUX_INITIALIZER_UNLOCKED;
static int16_t cmd_tgt[2], cmd_pwm[2];
static bool cmd_raw = false;
static uint32_t last_rx_ticks = 0;
static volatile uint32_t debug_until_ms = 0;
static volatile uint16_t rx_bad = 0;            // command frames with a bad checksum

// Latest IMU sample, encoded as in the telemetry frame, plus the yaw rate
// for the drive's turn check.
typedef struct {
    int16_t v[9];        // ax, ay, az, gx, gy, gz, roll, pitch, yaw
    float gz;            // rad/s, bias-corrected
    float ax, ay;        // m/s^2, filtered, sensor axes (horizontal: the board lies flat)
    uint64_t t_us;       // 0 until the first good sample
} imu_snapshot_t;
static portMUX_TYPE imu_mux = portMUX_INITIALIZER_UNLOCKED;
static imu_snapshot_t imu_snap;
static volatile uint16_t i2c_errors = 0;
static volatile uint8_t imu_chip_id = 0;
static volatile bool robot_stationary = true;   // for the gyro's z-bias tracking

// The hoverboard board's reports: written by hover_rx_task, read by the control and telemetry tasks.
static portMUX_TYPE board_mux = portMUX_INITIALIZER_UNLOCKED;
static hover_board_t board_state;
static volatile uint32_t board_rx_bad = 0;      // its frames with a bad checksum

static uint8_t reset_reason = 0;

static float bq_coeffs[5];
static float bq_w_ax[2] = {0}, bq_w_ay[2] = {0}, bq_w_az[2] = {0};
static float roll_est = 0, roll_bias = 0, pitch_est = 0, pitch_bias = 0, yaw_est = 0;
static float P_roll[2][2] = {{1,0},{0,1}}, P_pitch[2][2] = {{1,0},{0,1}};
static bool kf_seeded = false;

static uint8_t xor_bytes(const uint8_t *p, int n) {
    uint8_t c = 0;
    for (int i = 0; i < n; i++) { c ^= p[i]; }
    return c;
}

static void send_frame(tx_packet_t *p) {
    p->data[28] = xor_bytes(&p->data[2], 26);
    xQueueSend(tx_queue, p, 0);
}

// ==========================================================
// 2. BMI160 VƏ KF FUNKSİYALARI
// ==========================================================
static esp_err_t bmi160_read_regs(uint8_t reg, uint8_t *data, size_t len) {
    return i2c_master_write_read_device(I2C_NUM_0, BMI160_ADDR, &reg, 1, data, len, pdMS_TO_TICKS(I2C_TIMEOUT_MS));
}
static esp_err_t bmi160_write_reg(uint8_t reg, uint8_t data) {
    uint8_t write_buf[2] = {reg, data};
    return i2c_master_write_to_device(I2C_NUM_0, BMI160_ADDR, write_buf, 2, pdMS_TO_TICKS(I2C_TIMEOUT_MS));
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

// Bring the BMI160 up (at boot, and again if it stops answering). Returns
// true when it identified itself. The gyro bias is measured again only when
// the robot stood still the whole time (at boot it is assumed to).
static bool imu_setup(float g_bias[3], bool at_boot) {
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
    imu_chip_id = (chip_id_err == ESP_OK) ? chip_id : 0;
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

    // Data-ready interrupt -> INT1, push-pull, active-high. This matches the
    // ESP32 side (pull-down + POSEDGE) set up in app_main().
    bmi160_write_reg(0x50, 0x00); // INT_EN_0  = hepsi kapali
    bmi160_write_reg(0x51, 0x10); // INT_EN_1  = data-ready (bit4)
    bmi160_write_reg(0x52, 0x00); // INT_EN_2  = hepsi kapali
    bmi160_write_reg(0x56, 0x80); // INT_MAP_1 = data-ready -> INT1 (bit7)
    bmi160_write_reg(0x53, 0x0C); // INT_OUT_CTRL = INT1 output, push-pull, active-high

    // Gyro bias: 50 samples, one per tick (10 ms; pdMS_TO_TICKS(5) was 0
    // ticks at 100 Hz, so it averaged the same few samples over ~80 ms).
    uint8_t buf[6];
    float sum[3] = {0.0f, 0.0f, 0.0f};
    int n = 0;
    bool still = true;
    for (int i = 0; i < 50; i++) {
        if (bmi160_read_regs(0x0C, buf, 6) == ESP_OK) {
            sum[0] += (float)((int16_t)((buf[1] << 8) | buf[0])) * GYRO_RAW_TO_RAD_S;
            sum[1] += (float)((int16_t)((buf[3] << 8) | buf[2])) * GYRO_RAW_TO_RAD_S;
            sum[2] += (float)((int16_t)((buf[5] << 8) | buf[4])) * GYRO_RAW_TO_RAD_S;
            n++;
        }
        still = still && robot_stationary;
        vTaskDelay(1);
    }
    if (n > 0 && (at_boot || still)) {
        for (int k = 0; k < 3; k++) { g_bias[k] = sum[k] / (float)n; }
    }
    return chip_id_err == ESP_OK && chip_id == 0xD1;
}

// ==========================================================
// 3. HOVERBORD LÖVHƏSİ (UART1)
// ==========================================================
static void board_read(hover_board_t *b) {
    taskENTER_CRITICAL(&board_mux);
    *b = board_state;
    taskEXIT_CRITICAL(&board_mux);
}

static void hover_rx_task(void *arg) {
    static hl_parser_t parser;
    uint8_t buf[64];
    hl_frame_t f;
    while (1) {
        // The first byte wakes the task; what came with it is read at once.
        int n = uart_read_bytes(HOVER_UART, buf, 1, portMAX_DELAY);
        if (n != 1) { continue; }
        size_t more = 0;
        uart_get_buffered_data_len(HOVER_UART, &more);
        if (more > sizeof(buf) - 1) { more = sizeof(buf) - 1; }
        if (more > 0) {
            int m = uart_read_bytes(HOVER_UART, &buf[1], more, 0);
            if (m > 0) { n += m; }
        }
        uint64_t now = esp_timer_get_time();
        for (int i = 0; i < n; i++) {
            hl_push(&parser, buf[i]);
            while (hl_next(&parser, &f)) {
                taskENTER_CRITICAL(&board_mux);
                hover_board_frame(&board_state, &f, now);
                taskEXIT_CRITICAL(&board_mux);
            }
        }
        board_rx_bad = parser.bad;
    }
}

// ==========================================================
// 4. TASKLAR (RX, TX, IMU, TELEMETRİYA, İDARƏ)
// ==========================================================
static void rx_task(void *arg) {
    uint8_t b, type, payload[5];
    bool have_sync = false;
    int raw_in_row = 0;   // valid 0x35 frames in a row

    taskENTER_CRITICAL(&cmd_mux);
    last_rx_ticks = xTaskGetTickCount();
    taskEXIT_CRITICAL(&cmd_mux);

    while (1) {
        if (!have_sync) {
            if (uart_read_bytes(UART_NUM, &b, 1, portMAX_DELAY) != 1 || b != RX_SYNC0) { continue; }
        }
        have_sync = false;
        if (uart_read_bytes(UART_NUM, &type, 1, pdMS_TO_TICKS(10)) != 1) { continue; }
        if (type == RX_SYNC0) { have_sync = true; continue; }   // a stray 0xCC before the real one
        if (type != RX_SYNC1 && type != RX_SYNC1_PWM && type != RX_SYNC1_DEBUG) { continue; }
        if (uart_read_bytes(UART_NUM, payload, 5, pdMS_TO_TICKS(10)) != 5) { continue; }
        if (xor_bytes(payload, 4) != payload[4]) {
            if (rx_bad < 65535) { rx_bad++; }
            continue;
        }
        if (type == RX_SYNC1_DEBUG) {
            debug_until_ms = (uint32_t)(esp_timer_get_time() / 1000) + DEBUG_WINDOW_MS;
            continue;
        }
        bool raw = (type == RX_SYNC1_PWM);
        // The checksum doesn't cover the type byte: one flipped bit turns a
        // speed frame (0x34) into raw voltage (0x35). Calibration tools send raw
        // frames continuously, so the first one only arms the mode.
        raw_in_row = raw ? raw_in_row + 1 : 0;
        if (raw && raw_in_row < 2) { continue; }
        int32_t lim = raw ? HOVER_MAX_RAW : HOVER_MAX_TPS;
        int32_t l = (int16_t)((payload[1] << 8) | payload[0]);
        int32_t r = (int16_t)((payload[3] << 8) | payload[2]);
        l = (l > lim) ? lim : ((l < -lim) ? -lim : l);
        r = (r > lim) ? lim : ((r < -lim) ? -lim : r);
        taskENTER_CRITICAL(&cmd_mux);
        cmd_raw = raw;
        cmd_tgt[0] = raw ? 0 : (int16_t)l;
        cmd_tgt[1] = raw ? 0 : (int16_t)r;
        cmd_pwm[0] = raw ? (int16_t)l : 0;
        cmd_pwm[1] = raw ? (int16_t)r : 0;
        last_rx_ticks = xTaskGetTickCount();
        taskEXIT_CRITICAL(&cmd_mux);
    }
}

static void tx_task(void *arg) {
    tx_packet_t pkt;
    while (1) {
        if (xQueueReceive(tx_queue, &pkt, portMAX_DELAY)) {
            uart_write_bytes(UART_NUM, pkt.data, 29);
        }
    }
}

static void imu_task(void *arg) {
    uint8_t buf[12];
    float g_bias[3] = {0.0f, 0.0f, 0.0f};
    dsps_biquad_gen_lpf_f32(bq_coeffs, 0.1f, 0.707f);

    vTaskDelay(pdMS_TO_TICKS(100));
    imu_setup(g_bias, true);

    float gx = 0.0f, gy = 0.0f, gz = 0.0f, ax = 0.0f, ay = 0.0f, az = 0.0f;
    uint64_t last_t = esp_timer_get_time();
    uint32_t fails = 0;

    while (1) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        uint64_t curr_t = esp_timer_get_time();
        float dt = (curr_t - last_t) * 1e-6f;
        last_t = curr_t;
        if (dt > 0.05f) { dt = 0.05f; }

        if (bmi160_read_regs(0x0C, buf, 12) != ESP_OK) {
            if (i2c_errors < 65535) { i2c_errors++; }
            if (++fails >= IMU_REINIT_FAILS) {
                // The sensor stopped answering: bus recovery and a fresh start.
                // The motors don't wait for this (control_task runs apart).
                imu_setup(g_bias, false);
                kf_seeded = false;
                fails = 0;
                last_t = esp_timer_get_time();
            }
            continue;
        }
        fails = 0;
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

        if (robot_stationary) {
            g_bias[2] += 0.002f * gz;
        }

        imu_snapshot_t s = {
            .v = {(int16_t)(ax * 1000.0f), (int16_t)(ay * 1000.0f), (int16_t)(az * 1000.0f),
                  (int16_t)(gx * RAD_TO_DEG_MUL_10), (int16_t)(gy * RAD_TO_DEG_MUL_10), (int16_t)(gz * RAD_TO_DEG_MUL_10),
                  (int16_t)(roll_est * RAD_TO_DEG_MUL_100), (int16_t)(pitch_est * RAD_TO_DEG_MUL_100),
                  (int16_t)(yaw_est * RAD_TO_DEG_MUL_100)},
            .gz = gz,
            .ax = ax * 9.80665f,
            .ay = ay * 9.80665f,
            .t_us = curr_t,
        };
        taskENTER_CRITICAL(&imu_mux);
        imu_snap = s;
        taskEXIT_CRITICAL(&imu_mux);
    }
}

static void imu_read_snapshot(imu_snapshot_t *s) {
    taskENTER_CRITICAL(&imu_mux);
    *s = imu_snap;
    taskEXIT_CRITICAL(&imu_mux);
}

// Telemetry at its own steady rate: odometry as of now (the board reports it
// every 20 ms), IMU the latest sample (the status frame says whether it is alive).
static void telemetry_task(void *arg) {
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    tx_packet_t pkt;
    pkt.data[0] = 0xAA;
    pkt.data[1] = 0x55;
    while (1) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        esp_task_wdt_reset();
        hover_board_t b;
        board_read(&b);
        int32_t pos[2];
        hover_board_position(&b, esp_timer_get_time(), pos);
        imu_snapshot_t s;
        imu_read_snapshot(&s);
        memcpy(&pkt.data[2], s.v, sizeof(s.v));
        memcpy(&pkt.data[20], &pos[0], 4);
        memcpy(&pkt.data[24], &pos[1], 4);
        send_frame(&pkt);
    }
}

// Status frame (0x57), 10 Hz:
//   [2] protocol version  [3] firmware major  [4] minor
//   [5] fault code (hover_drive.h fault_code_t, 0 = none)  [6] fault wheel (0 none, 1 drive left, 2 drive right)
//   [7] flags (FLAG_*)  [8] reset reason (esp_reset_reason_t: 1 power-on, 9 brown-out, 4 panic, 6 task WDT, ...)
//   [9..12] uptime ms (uint32)  [13..14] I2C read errors  [15..16] bad command frames
//   [17..18] longest control-loop gap since boot, ms
//   [19..20] fault: target ticks/s  [21..22] measured ticks/s (int16, the latest fault)  [23..24] 0
//   [25..26] faults since boot  [27] IMU chip id (0xD1 = BMI160, 0 = no answer)
static void send_status(const hover_drive_t *d, uint8_t flags, uint32_t uptime_ms, uint16_t max_gap_ms) {
    tx_packet_t p;
    memset(&p, 0, sizeof(p));
    p.data[0] = 0xAA; p.data[1] = 0x57;
    p.data[2] = PROTOCOL_VERSION; p.data[3] = FW_VERSION_MAJOR; p.data[4] = FW_VERSION_MINOR;
    p.data[5] = d->fault.code; p.data[6] = d->fault.wheel;
    p.data[7] = flags; p.data[8] = reset_reason;
    uint16_t i2c = i2c_errors, bad = rx_bad;
    memcpy(&p.data[9], &uptime_ms, 4);
    memcpy(&p.data[13], &i2c, 2);
    memcpy(&p.data[15], &bad, 2);
    memcpy(&p.data[17], &max_gap_ms, 2);
    memcpy(&p.data[19], &d->fault.target, 2);
    memcpy(&p.data[21], &d->fault.measured, 2);
    memcpy(&p.data[25], &d->fault_count, 2);
    p.data[27] = imu_chip_id;
    send_frame(&p);
}

// Hoverboard board frame (0x59), 2 Hz (drive frame, little endian):
//   [2] LINK_VERSION of its firmware (0 = not answered yet)  [3] its STATE flags (hover_link.h HL_ST_*)
//   [4..5] battery 0.01 V (uint16)  [6..7] board temperature 0.1 C (int16)
//   [8] error left  [9] error right (HL_ERR_*)  [10..11] board uptime s (uint16)
//   [12..13] bad frames the board saw  [14..15] bad frames we saw  [16..17] restarts of the board (uint16)
//   [18..19] speed left  [20..21] speed right, mm/s (int16)
//   [22] bit 0 = it reports, bit 1 = ready (set up, follows our commands), bit 2 = motors switched off by a fault
static void send_board(const hover_drive_t *d, const hover_board_t *b, bool fresh) {
    tx_packet_t p;
    memset(&p, 0, sizeof(p));
    p.data[0] = 0xAA; p.data[1] = 0x59;
    uint32_t rx_bad32 = board_rx_bad;
    uint16_t ours = (uint16_t)(rx_bad32 > 65535 ? 65535 : rx_bad32);
    p.data[2] = b->version; p.data[3] = b->flags;
    memcpy(&p.data[4], &b->battery_cv, 2);
    memcpy(&p.data[6], &b->temp_c10, 2);
    p.data[8] = b->err[0]; p.data[9] = b->err[1];
    memcpy(&p.data[10], &b->uptime_s, 2);
    memcpy(&p.data[12], &b->bad_frames, 2);
    memcpy(&p.data[14], &ours, 2);
    memcpy(&p.data[16], &b->restarts, 2);
    memcpy(&p.data[18], b->speed, 4);
    p.data[22] = (fresh ? 1 : 0) | (d->ready ? 2 : 0) | (d->off ? 4 : 0);
    send_frame(&p);
}

static void control_task(void *arg) {
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    static hover_drive_t drive;
    uint64_t last_t = esp_timer_get_time();
    uint32_t max_gap_us = 0;
    int status_div = 0, board_div = 0;

    while (1) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        uint64_t now = esp_timer_get_time();
        uint32_t gap = (uint32_t)(now - last_t);
        last_t = now;
        if (gap > max_gap_us) { max_gap_us = gap; }
        esp_task_wdt_reset();
        float dt = fminf((float)gap * 1e-6f, 0.1f);

        hover_cmd_t cmd = {0};
        taskENTER_CRITICAL(&cmd_mux);
        bool cmd_timeout = (xTaskGetTickCount() - last_rx_ticks) * portTICK_PERIOD_MS > CMD_TIMEOUT_MS;
        if (cmd_timeout) {
            cmd_tgt[0] = cmd_tgt[1] = 0;
            cmd_pwm[0] = cmd_pwm[1] = 0;
            cmd_raw = false;
        }
        cmd.raw = cmd_raw;
        cmd.target[0] = cmd_tgt[0]; cmd.target[1] = cmd_tgt[1];
        cmd.pwm[0] = cmd_pwm[0]; cmd.pwm[1] = cmd_pwm[1];
        taskEXIT_CRITICAL(&cmd_mux);

        imu_snapshot_t s;
        imu_read_snapshot(&s);
        bool imu_fresh = s.t_us != 0 && (now - s.t_us) < IMU_FRESH_US;
        cmd.gyro_valid = imu_fresh;
        cmd.gyro_z = s.gz;

        hover_board_t b;
        board_read(&b);
        now = esp_timer_get_time();     // not older than any report just read

        if (gap > CTRL_GAP_FAULT_US) { hover_drive_trip(&drive, FAULT_CONTROL_TIMEOUT); }
        hover_out_t out;
        hover_drive_cycle(&drive, &cmd, &b, now, dt, &out);

        uint8_t f[HL_MAX_FRAME];
        if (out.send_setup) {
            int n = hl_build_setup(f, HOVER_CIRC_01MM, HOVER_SETUP_FLAGS);
            uart_write_bytes(HOVER_UART, f, n);
        }
        int n = hl_build_drive(f, out.mode, out.left, out.right, out.seq, HOVER_TTL_10MS);
        uart_write_bytes(HOVER_UART, f, n);

        bool idle = cmd.target[0] == 0 && cmd.target[1] == 0 && cmd.pwm[0] == 0 && cmd.pwm[1] == 0;
        bool fresh = b.t_state != 0 && (now - b.t_state) < 500000;
        // Without the board's reports nobody knows whether the robot rolls.
        robot_stationary = idle && fresh && abs(b.speed[0]) < 10 && abs(b.speed[1]) < 10;

        bool debug_on = (uint32_t)(now / 1000) < debug_until_ms;
        bool drivers_on = fresh && (b.flags & (HL_ST_OUT_LEFT | HL_ST_OUT_RIGHT)) != 0;
        uint8_t flags = (imu_fresh ? FLAG_IMU_OK : 0) | (drivers_on ? FLAG_DRIVERS_ON : 0)
                      | (cmd.raw ? FLAG_RAW_MODE : 0) | (cmd_timeout ? FLAG_CMD_TIMEOUT : 0)
                      | (debug_on ? FLAG_DEBUG_ON : 0);

        if (debug_on) {
            // int16: target l/r, measured l/r (ticks/s), sent to the board l/r (mm/s or raw), then
            // battery 0.01 V, temperature 0.1 C, ms since the last report, 0, 0, 0; fault code, flags
            tx_packet_t dbg;
            uint64_t age_ms = b.t_state ? (now - b.t_state) / 1000 : 30000;
            int16_t v[12] = {
                cmd.target[0], cmd.target[1],
                (int16_t)(abs(b.speed[0]) > 3200 ? 32000 : b.speed[0] * 10),
                (int16_t)(abs(b.speed[1]) > 3200 ? 32000 : b.speed[1] * 10),
                out.left, out.right, (int16_t)b.battery_cv, b.temp_c10,
                (int16_t)(age_ms > 30000 ? 30000 : age_ms), 0, 0, 0};
            dbg.data[0] = 0xAA; dbg.data[1] = 0x56;
            memcpy(&dbg.data[2], v, sizeof(v));
            dbg.data[26] = drive.fault.code;
            dbg.data[27] = flags;
            send_frame(&dbg);
        }
        if (++board_div >= BOARD_EVERY) {
            board_div = 0;
            send_board(&drive, &b, fresh);
        }
        if (++status_div >= STATUS_EVERY) {
            status_div = 0;
            uint32_t gap_ms = max_gap_us / 1000;
            send_status(&drive, flags, (uint32_t)(now / 1000), (uint16_t)(gap_ms > 65535 ? 65535 : gap_ms));
        }
    }
}

// esp_timer callbacks (esp_timer task, above every task of ours)
static void control_tick_cb(void *arg) { xTaskNotifyGive(control_task_handle); }
static void telemetry_tick_cb(void *arg) { xTaskNotifyGive(telemetry_task_handle); }

static void start_timer(esp_timer_cb_t cb, const char *name, uint64_t period_us) {
    esp_timer_create_args_t args = {.callback = cb, .name = name, .dispatch_method = ESP_TIMER_TASK};
    esp_timer_handle_t h;
    ESP_ERROR_CHECK(esp_timer_create(&args, &h));
    ESP_ERROR_CHECK(esp_timer_start_periodic(h, period_us));
}

// ==========================================================
// 5. ƏSAS SETUP (MAIN)
// ==========================================================
void app_main(void) {
    // The old BTS7960 enable pins stay low: if those drivers are still wired, they are off.
    gpio_config_t en_cfg = {.pin_bit_mask = (1ULL << 14) | (1ULL << 17), .mode = GPIO_MODE_OUTPUT};
    ESP_ERROR_CHECK(gpio_config(&en_cfg));
    gpio_set_level(14, 0);
    gpio_set_level(17, 0);

    // UART0 carries binary frames from the first one on: no log lines.
    esp_log_level_set("*", ESP_LOG_NONE);
    reset_reason = (uint8_t)esp_reset_reason();

    uart_config_t uart_cfg = { .baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE };
    ESP_ERROR_CHECK(uart_param_config(UART_NUM, &uart_cfg));
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM, BUF_SIZE * 2, BUF_SIZE * 2, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(HOVER_UART, &uart_cfg));
    ESP_ERROR_CHECK(uart_driver_install(HOVER_UART, BUF_SIZE * 2, BUF_SIZE * 2, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_set_pin(HOVER_UART, HOVER_TX_PIN, HOVER_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(gpio_pullup_en(HOVER_RX_PIN));    // wire off: a quiet line, not noise

    i2c_config_t conf = { .mode = I2C_MODE_MASTER, .sda_io_num = I2C_MASTER_SDA_IO, .scl_io_num = I2C_MASTER_SCL_IO, .sda_pullup_en = 1, .scl_pullup_en = 1, .master.clk_speed = 100000 };
    ESP_ERROR_CHECK(i2c_param_config(I2C_NUM_0, &conf));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_NUM_0, conf.mode, 0, 0, 0));

    gpio_config_t io_conf = { .pin_bit_mask = (1ULL << IMU_INT1_PIN), .mode = GPIO_MODE_INPUT, .pull_down_en = 1, .intr_type = GPIO_INTR_POSEDGE };
    ESP_ERROR_CHECK(gpio_config(&io_conf));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(IMU_INT1_PIN, bmi160_drdy_isr, NULL));

    tx_queue = xQueueCreate(16, sizeof(tx_packet_t));
    if (tx_queue == NULL) { abort(); }

    // A hung control or telemetry task reboots the board (and so stops the motors).
    esp_task_wdt_config_t twdt = {.timeout_ms = TWDT_TIMEOUT_MS,
                                  .idle_core_mask = (1 << portNUM_PROCESSORS) - 1,
                                  .trigger_panic = true};
    if (esp_task_wdt_reconfigure(&twdt) != ESP_OK) { ESP_ERROR_CHECK(esp_task_wdt_init(&twdt)); }

    // A task that can't be created (no memory) must not leave a board that
    // looks alive: abort, so it restarts and the PC sees the reset reason.
    // (Not inside an assert: with asserts compiled out the tasks would vanish.)
    BaseType_t ok = pdPASS;
    ok &= xTaskCreatePinnedToCore(tx_task, "uart_tx", 4096, NULL, 7, NULL, 0);
    ok &= xTaskCreatePinnedToCore(rx_task, "uart_rx", 4096, NULL, 9, NULL, 0);
    ok &= xTaskCreatePinnedToCore(hover_rx_task, "hover_rx", 4096, NULL, 9, NULL, 0);
    ok &= xTaskCreatePinnedToCore(telemetry_task, "telemetry", 4096, NULL, 8, &telemetry_task_handle, 0);
    ok &= xTaskCreatePinnedToCore(imu_task, "imu", 8192, NULL, 5, &imu_task_handle, 1);
    ok &= xTaskCreatePinnedToCore(control_task, "control", 6144, NULL, 10, &control_task_handle, 1);
    if (ok != pdPASS) { abort(); }

    start_timer(control_tick_cb, "control", CTRL_PERIOD_US);
    start_timer(telemetry_tick_cb, "telemetry", TELEMETRY_PERIOD_US);
}
