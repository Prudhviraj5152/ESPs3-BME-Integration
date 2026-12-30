/**
 * @file main.c
 * @brief ESP32-S3 BME688 (HP-354) Data Collector & BSEC 2.6.1.0 Live Classifier (ESP-IDF)
 *
 * Hardware:
 *   SDA  -> GPIO 8
 *   SCL  -> GPIO 9
 *   VCC  -> 3.3V
 *   GND  -> GND
 *   SDO  -> GND (I2C 0x76)
 */

#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "bme68x.h"
#include "bsec_interface.h"
#include "bsec_serialized_configurations_selectivity.h"

#ifndef BSEC_CHECK_INPUT
#define BSEC_CHECK_INPUT(x, shift) ((x) & (1U << ((shift) - 1U)))
#endif

#define TAG "ESPs3_BME866"

/* I2C Pinout for ESP32-S3 */
#define BME_I2C_PORT        I2C_NUM_0
#define BME_I2C_SDA_PIN     8
#define BME_I2C_SCL_PIN     9
#define BME_I2C_FREQ_HZ     100000
#define BME_I2C_ADDR        0x76
#define BME_I2C_TIMEOUT_MS  100

#define REC_INTERVAL_MS     12000

typedef enum {
    APP_MODE_IDLE = 0,
    APP_MODE_RECORDING,
    APP_MODE_LIVE
} app_mode_t;

static volatile app_mode_t s_mode = APP_MODE_IDLE;
static char                s_label[48] = "NORMAL_AIR";
static uint32_t            s_rec_count = 0;
static uint32_t            s_live_count = 0;
static uint32_t            s_live_last_ms = 0;

static bme68x_dev_t             s_bme_dev = {0};
static uint8_t                  s_i2c_addr = BME_I2C_ADDR;
static i2c_master_bus_handle_t  s_i2c_bus = NULL;
static i2c_master_dev_handle_t  s_i2c_dev = NULL;
static float               s_last_t = 0.0f;
static float               s_last_h = 0.0f;
static float               s_last_p = 0.0f;
static float               s_last_r0 = 0.0f;

/* BSEC2 Runtime State */
static bool                  s_bsec_ready = false;
static bool                  s_bsec_cfg_ok = false;
static bsec_version_t        s_bsec_ver = {0};
static bsec_library_return_t s_bsec_err = BSEC_OK;
static uint8_t               s_bsec_work_buf[BSEC_MAX_WORKBUFFER_SIZE];
static bsec_bme_settings_t   s_bsec_settings;
static uint8_t               s_bsec_op_mode = BME68X_SLEEP_MODE;
static uint32_t              s_bsec_process_mask = 0;
static uint8_t               s_last_live_meas_idx = 0xFF;
static uint8_t               s_last_live_gas_idx = 0xFF;
static int64_t               s_last_live_sample_ns = 0;

/* Match the exact class order exported from Bosch BME AI-Studio */
static const char * const s_class_names[3] = { "NORMAL_AIR", "SMOKE", "DHOOP" };

/* -------------------------------------------------------------------------
 * I2C & PLATFORM GLUE FOR BME68X
 * ------------------------------------------------------------------------- */
static int8_t esp_i2c_read(uint8_t reg_addr, uint8_t *reg_data, uint32_t len, void *intf_ptr)
{
    (void)intf_ptr;
    if (!s_i2c_dev) return BME68X_E_COM_FAIL;
    esp_err_t err = i2c_master_transmit_receive(
        s_i2c_dev, &reg_addr, 1, reg_data, len, BME_I2C_TIMEOUT_MS);
    if (err != ESP_OK && s_i2c_bus) {
        i2c_master_bus_reset(s_i2c_bus);
    }
    return (err == ESP_OK) ? BME68X_OK : BME68X_E_COM_FAIL;
}

static int8_t esp_i2c_write(uint8_t reg_addr, const uint8_t *reg_data, uint32_t len, void *intf_ptr)
{
    (void)intf_ptr;
    if (!s_i2c_dev) return BME68X_E_COM_FAIL;
    uint8_t buf[64];
    if (len + 1 > sizeof(buf)) return BME68X_E_COM_FAIL;
    buf[0] = reg_addr;
    memcpy(&buf[1], reg_data, len);
    esp_err_t err = i2c_master_transmit(
        s_i2c_dev, buf, len + 1, BME_I2C_TIMEOUT_MS);
    if (err != ESP_OK && s_i2c_bus) {
        i2c_master_bus_reset(s_i2c_bus);
    }
    return (err == ESP_OK) ? BME68X_OK : BME68X_E_COM_FAIL;
}

static void esp_delay_us(uint32_t period_us, void *intf_ptr)
{
    (void)intf_ptr;
    if (period_us >= 1000U) {
        vTaskDelay(pdMS_TO_TICKS(period_us / 1000U));
        uint32_t rem = period_us % 1000U;
        if (rem > 0) esp_rom_delay_us(rem);
    } else if (period_us > 0) {
        esp_rom_delay_us(period_us);
    }
}

static int bme_hw_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = BME_I2C_PORT,
        .sda_io_num = BME_I2C_SDA_PIN,
        .scl_io_num = BME_I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &s_i2c_bus));

    s_i2c_addr = BME_I2C_ADDR;
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = s_i2c_addr,
        .scl_speed_hz = BME_I2C_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &s_i2c_dev));

    s_bme_dev.intf_ptr = &s_i2c_addr;
    s_bme_dev.read = esp_i2c_read;
    s_bme_dev.write = esp_i2c_write;
    s_bme_dev.delay_us = esp_delay_us;
    s_bme_dev.amb_temp = 25;

    if (bme68x_init(&s_bme_dev) != BME68X_OK) {
        i2c_master_bus_rm_device(s_i2c_dev);
        s_i2c_dev = NULL;
        s_i2c_addr = 0x77;
        dev_cfg.device_address = s_i2c_addr;
        ESP_ERROR_CHECK(i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &s_i2c_dev));
        if (bme68x_init(&s_bme_dev) != BME68X_OK) {
            ESP_LOGE(TAG, "BME688 not found at 0x76 or 0x77 (SDA=%d, SCL=%d)", BME_I2C_SDA_PIN, BME_I2C_SCL_PIN);
            return -1;
        }
    }
    ESP_LOGI(TAG, "BME688 detected at 0x%02X (chip_id=0x%02X)", s_i2c_addr, s_bme_dev.chip_id);
    return 0;
}

/* -------------------------------------------------------------------------
 * BSEC 2.6.1.0 SETUP
 * ------------------------------------------------------------------------- */
static int bsec2_setup_and_verify(void)
{
    s_bsec_ready = false;
    s_bsec_cfg_ok = false;

    s_bsec_err = bsec_init();
    if (s_bsec_err != BSEC_OK) {
        printf("[BSEC2 ERR] bsec_init failed: %d\n", (int)s_bsec_err);
        return -1;
    }

    bsec_get_version(&s_bsec_ver);

    s_bsec_err = bsec_set_configuration(
        bsec_config_selectivity,
        (uint32_t)sizeof(bsec_config_selectivity),
        s_bsec_work_buf,
        (uint32_t)sizeof(s_bsec_work_buf));
    if (s_bsec_err != BSEC_OK) {
        printf("[BSEC2 ERR] bsec_set_configuration failed: %d\n", (int)s_bsec_err);
        return -2;
    }

    static uint8_t rb_cfg[BSEC_MAX_PROPERTY_BLOB_SIZE];
    uint32_t rb_len = 0;
    if (bsec_get_configuration(0, rb_cfg, (uint32_t)sizeof(rb_cfg),
                               s_bsec_work_buf, (uint32_t)sizeof(s_bsec_work_buf), &rb_len) == BSEC_OK && rb_len > 0) {
        s_bsec_cfg_ok = true;
    }

    bsec_sensor_configuration_t req[8];
    req[0] = (bsec_sensor_configuration_t){ BSEC_SAMPLE_RATE_SCAN, BSEC_OUTPUT_GAS_ESTIMATE_1 };
    req[1] = (bsec_sensor_configuration_t){ BSEC_SAMPLE_RATE_SCAN, BSEC_OUTPUT_GAS_ESTIMATE_2 };
    req[2] = (bsec_sensor_configuration_t){ BSEC_SAMPLE_RATE_SCAN, BSEC_OUTPUT_GAS_ESTIMATE_3 };
    req[3] = (bsec_sensor_configuration_t){ BSEC_SAMPLE_RATE_SCAN, BSEC_OUTPUT_RAW_TEMPERATURE };
    req[4] = (bsec_sensor_configuration_t){ BSEC_SAMPLE_RATE_SCAN, BSEC_OUTPUT_RAW_PRESSURE };
    req[5] = (bsec_sensor_configuration_t){ BSEC_SAMPLE_RATE_SCAN, BSEC_OUTPUT_RAW_HUMIDITY };
    req[6] = (bsec_sensor_configuration_t){ BSEC_SAMPLE_RATE_SCAN, BSEC_OUTPUT_RAW_GAS };
    req[7] = (bsec_sensor_configuration_t){ BSEC_SAMPLE_RATE_SCAN, BSEC_OUTPUT_RAW_GAS_INDEX };

    bsec_sensor_configuration_t req_phys[BSEC_MAX_PHYSICAL_SENSOR];
    uint8_t n_phys = BSEC_MAX_PHYSICAL_SENSOR;
    s_bsec_err = bsec_update_subscription(req, 8, req_phys, &n_phys);
    if (s_bsec_err != BSEC_OK) {
        printf("[BSEC2 ERR] bsec_update_subscription failed: %d\n", (int)s_bsec_err);
        return -3;
    }

    memset(&s_bsec_settings, 0, sizeof(s_bsec_settings));
    s_bsec_op_mode = BME68X_SLEEP_MODE;
    s_bsec_ready = true;
    return 0;
}

/* -------------------------------------------------------------------------
 * COMMAND HANDLER
 * ------------------------------------------------------------------------- */
static void sanitize_label(char *dst, const char *src, size_t max_len)
{
    size_t d = 0;
    for (size_t i = 0; src && src[i] && d + 1 < max_len; i++) {
        char c = src[i];
        if (isalnum((unsigned char)c) || c == '_' || c == '-') {
            dst[d++] = (char)toupper((unsigned char)c);
        } else if (isspace((unsigned char)c)) {
            dst[d++] = '_';
        }
    }
    dst[d] = '\0';
    if (d == 0) strncpy(dst, "NORMAL_AIR", max_len - 1);
}

static void handle_command(char *line)
{
    size_t len = strlen(line);
    while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n' || isspace((unsigned char)line[len - 1]))) {
        line[--len] = '\0';
    }
    char *cmd = line;
    while (*cmd && isspace((unsigned char)*cmd)) cmd++;
    if (*cmd == '\0') return;

    char upper[128];
    size_t i = 0;
    for (; cmd[i] && i + 1 < sizeof(upper); i++) {
        upper[i] = (char)toupper((unsigned char)cmd[i]);
    }
    upper[i] = '\0';

    if (strncmp(upper, "START", 5) == 0) {
        const char *lbl = cmd + 5;
        while (*lbl && isspace((unsigned char)*lbl)) lbl++;
        sanitize_label(s_label, (*lbl ? lbl : "NORMAL_AIR"), sizeof(s_label));
        s_rec_count = 0;
        s_mode = APP_MODE_RECORDING;
        printf("[REC_START] %s,%d\n", s_label, REC_INTERVAL_MS / 1000);
        fflush(stdout);
    } else if (strcmp(upper, "STOP") == 0) {
        if (s_mode == APP_MODE_RECORDING) {
            s_mode = APP_MODE_IDLE;
            bme68x_set_op_mode(BME68X_SLEEP_MODE, &s_bme_dev);
            s_bsec_op_mode = BME68X_SLEEP_MODE;
            printf("[REC_STOP] %s,%lu\n", s_label, (unsigned long)s_rec_count);
        } else if (s_mode == APP_MODE_LIVE) {
            s_mode = APP_MODE_IDLE;
            bme68x_set_op_mode(BME68X_SLEEP_MODE, &s_bme_dev);
            s_bsec_op_mode = BME68X_SLEEP_MODE;
            printf("LIVE: Stopped.\n");
        } else {
            printf("IDLE: Nothing running.\n");
        }
        fflush(stdout);
    } else if (strcmp(upper, "LIVE") == 0 || strcmp(upper, "LIVE ON") == 0) {
        if (!s_bsec_ready && bsec2_setup_and_verify() != 0) {
            printf("LIVE ERR: BSEC2 init failed (%d)\n", (int)s_bsec_err);
        } else {
            memset(&s_bsec_settings, 0, sizeof(s_bsec_settings));
            s_bsec_op_mode = BME68X_SLEEP_MODE;
            s_bsec_process_mask = 0;
            s_last_live_meas_idx = 0xFF;
            s_last_live_gas_idx = 0xFF;
            s_last_live_sample_ns = 0;
            s_live_count = 0;
            s_live_last_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
            s_mode = APP_MODE_LIVE;
            printf("LIVE: BSEC2 started (v%u.%u.%u.%u, cfg=%s). Streaming match %%.\n",
                   s_bsec_ver.major, s_bsec_ver.minor,
                   s_bsec_ver.major_bugfix, s_bsec_ver.minor_bugfix,
                   s_bsec_cfg_ok ? "OK" : "ERR");
        }
        fflush(stdout);
    } else if (strcmp(upper, "LIVE OFF") == 0 || strcmp(upper, "LIVE STOP") == 0) {
        s_mode = APP_MODE_IDLE;
        bme68x_set_op_mode(BME68X_SLEEP_MODE, &s_bme_dev);
        s_bsec_op_mode = BME68X_SLEEP_MODE;
        printf("LIVE: Stopped.\n");
        fflush(stdout);
    } else if (strcmp(upper, "BSEC") == 0) {
        printf("BSEC2: v%u.%u.%u.%u | Ready:%s | Cfg:%s | Mode:%d\n",
               s_bsec_ver.major, s_bsec_ver.minor,
               s_bsec_ver.major_bugfix, s_bsec_ver.minor_bugfix,
               s_bsec_ready ? "OK" : "NOT_INIT",
               s_bsec_cfg_ok ? "OK" : "ERR",
               (int)s_mode);
        fflush(stdout);
    } else if (strcmp(upper, "STATUS") == 0) {
        const char *mstr = (s_mode == APP_MODE_RECORDING) ? "RECORDING" :
                           (s_mode == APP_MODE_LIVE) ? "LIVE" : "IDLE";
        printf("STATUS: %s | Sensor:0x%02X | T:%.2fC H:%.2f%% P:%.2fhPa R0:%.1f Ohm\n",
               mstr, s_i2c_addr, s_last_t, s_last_h, s_last_p, s_last_r0);
        fflush(stdout);
    } else if (strcmp(upper, "HELP") == 0 || strcmp(upper, "?") == 0) {
        printf("CMD: START <LABEL>, STOP, LIVE, LIVE OFF, BSEC, STATUS, HELP\n");
        fflush(stdout);
    } else {
        printf("Unknown cmd '%s'. Send HELP.\n", cmd);
        fflush(stdout);
    }
}

static void cmd_reader_task(void *arg)
{
    (void)arg;
    char buf[128];
    size_t pos = 0;
    uint8_t ch = 0;

    while (1) {
        int n = uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(20));
        if (n > 0) {
            if (ch == '\n' || ch == '\r') {
                if (pos > 0) {
                    buf[pos] = '\0';
                    handle_command(buf);
                    pos = 0;
                }
            } else if (pos + 1 < sizeof(buf)) {
                buf[pos++] = (char)ch;
            }
        }
    }
}

/* -------------------------------------------------------------------------
 * BME688 WORKER TASK (RECORDING + LIVE BSEC2)
 * ------------------------------------------------------------------------- */
static void bme_worker_task(void *arg)
{
    (void)arg;
    float r_gas[10];
    float t = 0.0f, h = 0.0f, p = 0.0f;

    while (1) {
        if (s_mode == APP_MODE_LIVE && s_bsec_ready) {
            int64_t now_ns = esp_timer_get_time() * 1000LL;
            bool forced_trigger = false;

            if (now_ns >= s_bsec_settings.next_call) {
                s_bsec_err = bsec_sensor_control(now_ns, &s_bsec_settings);
                if (s_bsec_settings.process_data != 0) {
                    s_bsec_process_mask = s_bsec_settings.process_data;
                }

                if (s_bsec_settings.op_mode == BME68X_PARALLEL_MODE && s_bsec_op_mode != BME68X_PARALLEL_MODE) {
                    bme68x_conf_t b_conf = {0};
                    bme68x_get_conf(&b_conf, &s_bme_dev);
                    b_conf.os_temp = s_bsec_settings.temperature_oversampling;
                    b_conf.os_pres = s_bsec_settings.pressure_oversampling;
                    b_conf.os_hum  = s_bsec_settings.humidity_oversampling;
                    bme68x_set_conf(&b_conf, &s_bme_dev);

                    uint32_t meas_us = bme68x_get_meas_dur(BME68X_PARALLEL_MODE, &b_conf, &s_bme_dev);
                    bme68x_heatr_conf_t h_conf = {0};
                    for (uint8_t k = 0; k < 10; k++) {
                        h_conf.temp_prof[k] = s_bsec_settings.heater_temperature_profile[k];
                        h_conf.dur_prof[k]  = s_bsec_settings.heater_duration_profile[k];
                    }
                    h_conf.profile_len = s_bsec_settings.heater_profile_len;
                    h_conf.shared_heatr_dur = (uint16_t)(140U - (meas_us / 1000U));
                    bme68x_set_heatr_conf(BME68X_PARALLEL_MODE, &h_conf, &s_bme_dev);
                    bme68x_set_op_mode(BME68X_PARALLEL_MODE, &s_bme_dev);
                    s_bsec_op_mode = BME68X_PARALLEL_MODE;
                } else if (s_bsec_settings.op_mode == BME68X_FORCED_MODE) {
                    bme68x_conf_t b_conf = {0};
                    bme68x_get_conf(&b_conf, &s_bme_dev);
                    b_conf.os_temp = s_bsec_settings.temperature_oversampling;
                    b_conf.os_pres = s_bsec_settings.pressure_oversampling;
                    b_conf.os_hum  = s_bsec_settings.humidity_oversampling;
                    bme68x_set_conf(&b_conf, &s_bme_dev);

                    bme68x_heatr_conf_t h_conf = {0};
                    h_conf.temp_prof[0] = s_bsec_settings.heater_temperature;
                    h_conf.dur_prof[0]  = s_bsec_settings.heater_duration;
                    h_conf.profile_len  = 1;
                    bme68x_set_heatr_conf(BME68X_FORCED_MODE, &h_conf, &s_bme_dev);
                    bme68x_set_op_mode(BME68X_FORCED_MODE, &s_bme_dev);
                    uint32_t meas_us = bme68x_get_meas_dur(BME68X_FORCED_MODE, &b_conf, &s_bme_dev);
                    vTaskDelay(pdMS_TO_TICKS((meas_us / 1000U) + s_bsec_settings.heater_duration + 5U));
                    s_bsec_op_mode = BME68X_FORCED_MODE;
                    forced_trigger = true;
                } else if (s_bsec_settings.op_mode == BME68X_SLEEP_MODE && s_bsec_op_mode != BME68X_SLEEP_MODE) {
                    bme68x_set_op_mode(BME68X_SLEEP_MODE, &s_bme_dev);
                    s_bsec_op_mode = BME68X_SLEEP_MODE;
                }
            }

            uint32_t pmask = (s_bsec_settings.process_data != 0) ? s_bsec_settings.process_data : s_bsec_process_mask;
            if (pmask != 0 && ((s_bsec_op_mode == BME68X_PARALLEL_MODE) || (forced_trigger && s_bsec_settings.trigger_measurement))) {
                bme68x_data_t samples[3];
                uint8_t n_data = 0;
                if (bme68x_get_data(s_bsec_op_mode, samples, &n_data, &s_bme_dev) == BME68X_OK && n_data > 0) {
                    for (uint8_t si = 0; si < n_data; si++) {
                        bme68x_data_t sample = samples[si];
                        if (!(sample.status & BME68X_GASM_VALID_MSK)) continue;
                        if (s_bsec_op_mode == BME68X_PARALLEL_MODE &&
                            sample.meas_index == s_last_live_meas_idx &&
                            sample.gas_index == s_last_live_gas_idx) {
                            continue;
                        }
                        s_last_live_meas_idx = sample.meas_index;
                        s_last_live_gas_idx = sample.gas_index;

                        bsec_input_t inputs[5];
                        uint8_t n_in = 0;
                        int64_t sample_ns = esp_timer_get_time() * 1000LL;
                        if (sample_ns <= s_last_live_sample_ns) {
                            sample_ns = s_last_live_sample_ns + 1000000LL;
                        }
                        s_last_live_sample_ns = sample_ns;

                        if (BSEC_CHECK_INPUT(pmask, BSEC_INPUT_TEMPERATURE)) {
                            inputs[n_in++] = (bsec_input_t){ sample_ns, sample.temperature, 1, BSEC_INPUT_TEMPERATURE };
                        }
                        if (BSEC_CHECK_INPUT(pmask, BSEC_INPUT_HUMIDITY)) {
                            inputs[n_in++] = (bsec_input_t){ sample_ns, sample.humidity, 1, BSEC_INPUT_HUMIDITY };
                        }
                        if (BSEC_CHECK_INPUT(pmask, BSEC_INPUT_PRESSURE)) {
                            inputs[n_in++] = (bsec_input_t){ sample_ns, sample.pressure, 1, BSEC_INPUT_PRESSURE };
                        }
                        if (BSEC_CHECK_INPUT(pmask, BSEC_INPUT_GASRESISTOR)) {
                            inputs[n_in++] = (bsec_input_t){ sample_ns, sample.gas_resistance, 1, BSEC_INPUT_GASRESISTOR };
                        }
                        if (BSEC_CHECK_INPUT(pmask, BSEC_INPUT_PROFILE_PART)) {
                            float part = (s_bsec_op_mode == BME68X_FORCED_MODE) ? 0.0f : (float)sample.gas_index;
                            inputs[n_in++] = (bsec_input_t){ sample_ns, part, 1, BSEC_INPUT_PROFILE_PART };
                        }

                        if (n_in > 0) {
                            /* printf("[BSEC2 STEP] idx=%u/9 | R_gas=%lu Ohm | T=%.1fC\n",
                                   (unsigned int)sample.gas_index,
                                   (unsigned long)sample.gas_resistance,
                                   sample.temperature); */

                            bsec_output_t outputs[BSEC_NUMBER_OUTPUTS];
                            uint8_t n_out = BSEC_NUMBER_OUTPUTS;
                            bsec_library_return_t rc = bsec_do_steps(inputs, n_in, outputs, &n_out);
                            if (rc != BSEC_OK) {
                                printf("[BSEC2 ERR] bsec_do_steps rc=%d\n", (int)rc);
                            } else if (n_out > 0) {
                                float est[3] = {0.0f, 0.0f, 0.0f};
                                uint8_t acc = 0;
                                bool has_est = false;
                                for (uint8_t oi = 0; oi < n_out; oi++) {
                                    if (outputs[oi].sensor_id >= BSEC_OUTPUT_GAS_ESTIMATE_1 &&
                                        outputs[oi].sensor_id <= BSEC_OUTPUT_GAS_ESTIMATE_3) {
                                        uint8_t ci = (uint8_t)(outputs[oi].sensor_id - BSEC_OUTPUT_GAS_ESTIMATE_1);
                                        est[ci] = outputs[oi].signal * 100.0f;
                                        acc = outputs[oi].accuracy;
                                        has_est = true;
                                    }
                                }
                                if (has_est) {
                                    uint8_t best = 0;
                                    for (uint8_t ci = 1; ci < 3; ci++) {
                                        if (est[ci] > est[best]) best = ci;
                                    }
                                    s_live_count++;
                                    s_last_t = sample.temperature;
                                    s_last_h = sample.humidity;
                                    s_last_p = sample.pressure;
                                    s_last_r0 = sample.gas_resistance;

                                    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
                                    uint32_t dt_ms = (s_live_last_ms > 0 && now_ms >= s_live_last_ms) ? (now_ms - s_live_last_ms) : 0;
                                    s_live_last_ms = now_ms;

                                    if (acc >= 3) {
                                        printf("[LIVE BSEC2 #%lu | dt=%lums | VALID] MATCH=%s (%.1f%%) | %s=%.1f%% %s=%.1f%% %s=%.1f%% | Acc=%u | T:%.2fC H:%.2f%% P:%.2fhPa\n",
                                               (unsigned long)s_live_count, (unsigned long)dt_ms,
                                               s_class_names[best], est[best],
                                               s_class_names[0], est[0],
                                               s_class_names[1], est[1],
                                               s_class_names[2], est[2],
                                               (unsigned int)acc,
                                               sample.temperature, sample.humidity, sample.pressure);
                                    } else {
                                        printf("[LIVE BSEC2 #%lu | dt=%lums | WARMING_UP] Collecting 10-step features... | Acc=%u | T:%.2fC H:%.2f%% P:%.2fhPa\n",
                                               (unsigned long)s_live_count, (unsigned long)dt_ms,
                                               (unsigned int)acc,
                                               sample.temperature, sample.humidity, sample.pressure);
                                    }
                                    fflush(stdout);
                                }
                            }
                        }
                    }
                }
            }
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        if (s_mode == APP_MODE_RECORDING) {
            uint32_t t_start = (uint32_t)(esp_timer_get_time() / 1000LL);
            int8_t rslt = bme68x_perform_10step_scan(&s_bme_dev, r_gas, &t, &h, &p);
            if (rslt == BME68X_OK && s_mode == APP_MODE_RECORDING) {
                s_rec_count++;
                s_last_t = t;
                s_last_h = h;
                s_last_p = p;
                s_last_r0 = r_gas[0];

                printf("[DATA_RAW] %lu,%lu,%s,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\n",
                       (unsigned long)t_start,
                       (unsigned long)s_rec_count,
                       s_label,
                       t, h, p,
                       r_gas[0], r_gas[1], r_gas[2], r_gas[3], r_gas[4],
                       r_gas[5], r_gas[6], r_gas[7], r_gas[8], r_gas[9]);
                fflush(stdout);
            } else if (rslt != BME68X_OK) {
                printf("[REC ERR] bme68x_perform_10step_scan failed: %d\n", (int)rslt);
                fflush(stdout);
            }

            uint32_t elapsed = (uint32_t)(esp_timer_get_time() / 1000LL) - t_start;
            if (REC_INTERVAL_MS > elapsed) {
                /* Wake early if STOP arrives */
                uint32_t wait_ms = REC_INTERVAL_MS - elapsed;
                while (wait_ms > 0 && s_mode == APP_MODE_RECORDING) {
                    uint32_t step = (wait_ms > 100) ? 100 : wait_ms;
                    vTaskDelay(pdMS_TO_TICKS(step));
                    wait_ms -= step;
                }
            }
            continue;
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void app_main(void)
{
    uart_driver_install(UART_NUM_0, 512, 512, 0, NULL, 0);
    uart_vfs_dev_use_driver(UART_NUM_0);

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) 
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    if (bme_hw_init() != 0) 
    {
        printf("[BOOT ERR] BME688 init failed! Check SDA=GPIO%d, SCL=GPIO%d, 3.3V, GND.\n",
               BME_I2C_SDA_PIN, BME_I2C_SCL_PIN);
    } 
    else
    {
        printf("[READY] ESP32-S3 BME688 (0x%02X) Ready. Send HELP, START <LABEL>, STOP, or LIVE.\n", s_i2c_addr);
    }
    fflush(stdout);

    xTaskCreate(cmd_reader_task, "cmd_reader", 4096, NULL, 5, NULL);
    xTaskCreate(bme_worker_task, "bme_worker", 8192, NULL, 5, NULL);
}
