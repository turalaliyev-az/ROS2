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
#define MAX_PWM_LIMIT               500

#define MOTOR_DIR_L  1
#define MOTOR_DIR_R  1
#define ENC_DIR_L    1
#define ENC_DIR_R    1

#define GYRO_RAW_TO_RAD_S    0.001064225f
#define ACCEL_RAW_TO_G       0.00006103515f
#define RAD_TO_DEG_MUL_10    572.957795f
#define RAD_TO_DEG_MUL_100   5729.57795f

static const char *TAG = "imu";

static TaskHandle_t imu_task_handle = NULL;

typedef struct {
    uint8_t data[29];
} tx_packet_t;
static QueueHandle_t tx_queue;

volatile int16_t cmd_pwm_l = 0;
volatile int16_t cmd_pwm_r = 0;
volatile uint32_t last_rx_ticks = 0;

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
static int32_t enc_l_total = 0, enc_r_total = 0;
static int prev_l = 0, prev_r = 0;
static float filt_l_spd = 0.0f, filt_r_spd = 0.0f;

static void encoder_init(void) {
    pcnt_unit_config_t cfg = {.low_limit = -32768, .high_limit = 32767};
    pcnt_glitch_filter_config_t filt = {.max_glitch_ns = 1000};

    pcnt_new_unit(&cfg, &enc_l_unit); pcnt_unit_set_glitch_filter(enc_l_unit, &filt);
    pcnt_chan_config_t ch_l = {.edge_gpio_num = 4, .level_gpio_num = 5};
    pcnt_channel_handle_t ch_lh; pcnt_new_channel(enc_l_unit, &ch_l, &ch_lh);
    pcnt_channel_set_edge_action(ch_lh, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(ch_lh, PCNT_CHANNEL_LEVEL_ACTION_INVERSE, PCNT_CHANNEL_LEVEL_ACTION_KEEP);
    pcnt_unit_enable(enc_l_unit); pcnt_unit_start(enc_l_unit);

    pcnt_new_unit(&cfg, &enc_r_unit); pcnt_unit_set_glitch_filter(enc_r_unit, &filt);
    pcnt_chan_config_t ch_r = {.edge_gpio_num = 6, .level_gpio_num = 7};
    pcnt_channel_handle_t ch_rh; pcnt_new_channel(enc_r_unit, &ch_r, &ch_rh);
    pcnt_channel_set_edge_action(ch_rh, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(ch_rh, PCNT_CHANNEL_LEVEL_ACTION_INVERSE, PCNT_CHANNEL_LEVEL_ACTION_KEEP);
    pcnt_unit_enable(enc_r_unit); pcnt_unit_start(enc_r_unit);
}

static void encoder_read(int32_t *l_tot, int32_t *r_tot, int32_t *l_spd, int32_t *r_spd, float dt) {
    int raw_l = 0, raw_r = 0;
    pcnt_unit_get_count(enc_l_unit, &raw_l);
    pcnt_unit_get_count(enc_r_unit, &raw_r);

    int32_t dl = raw_l - prev_l;
    if (dl > 16384) { dl -= 65536; } else if (dl < -16384) { dl += 65536; }
    int32_t dr = raw_r - prev_r;
    if (dr > 16384) { dr -= 65536; } else if (dr < -16384) { dr += 65536; }

    dl *= ENC_DIR_L; dr *= ENC_DIR_R;
    enc_l_total += dl; enc_r_total += dr;
    prev_l = raw_l; prev_r = raw_r;

    *l_tot = enc_l_total; *r_tot = enc_r_total;

    if (dt > 0.0001f) {
        float inv_dt = 1.0f / dt;
        filt_l_spd += 0.5f * (((float)dl * inv_dt) - filt_l_spd);
        filt_r_spd += 0.5f * (((float)dr * inv_dt) - filt_r_spd);
    }

    *l_spd = (int32_t)filt_l_spd; *r_spd = (int32_t)filt_r_spd;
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

// ==========================================================
// 4. TASKLAR (RX, TX, IMU)
// ==========================================================
void rx_task(void *arg) {
    uint8_t b;
    uint8_t payload[5];

    last_rx_ticks = xTaskGetTickCount();

    while (1) {
        if (uart_read_bytes(UART_NUM, &b, 1, portMAX_DELAY) == 1 && b == 0xCC) {
            if (uart_read_bytes(UART_NUM, &b, 1, portMAX_DELAY) == 1 && b == 0x33) {
                if (uart_read_bytes(UART_NUM, payload, 5, pdMS_TO_TICKS(10)) == 5) {

                    uint8_t chk = payload[0] ^ payload[1] ^ payload[2] ^ payload[3];

                    if (chk == payload[4]) {
                        cmd_pwm_l = (int16_t)((payload[1] << 8) | payload[0]);
                        cmd_pwm_r = (int16_t)((payload[3] << 8) | payload[2]);
                        last_rx_ticks = xTaskGetTickCount();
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

        int32_t enc_l = 0, enc_r = 0, l_spd = 0, r_spd = 0;
        encoder_read(&enc_l, &enc_r, &l_spd, &r_spd, dt);

        if (cmd_pwm_l == 0 && cmd_pwm_r == 0 && abs(l_spd) < 5 && abs(r_spd) < 5) {
            g_bias[2] += 0.002f * gz;
        }

        uint32_t current_ticks = xTaskGetTickCount();
        if ((current_ticks - last_rx_ticks) * portTICK_PERIOD_MS > 200) {
            cmd_pwm_l = 0;
            cmd_pwm_r = 0;
        }

        motor_set(LEDC_CHANNEL_0, LEDC_CHANNEL_1, (int32_t)cmd_pwm_r * MOTOR_DIR_R); // SAĞ (Ch 0,1)
        motor_set(LEDC_CHANNEL_2, LEDC_CHANNEL_3, (int32_t)cmd_pwm_l * MOTOR_DIR_L); // SOL (Ch 2,3)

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
