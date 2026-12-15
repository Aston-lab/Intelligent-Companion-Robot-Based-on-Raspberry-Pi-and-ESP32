#include "ina226_battery.h"
#include "config.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"

static const char *TAG = "BSP_BATTERY";

#define INA226_ADDR                0x40
#define INA226_REG_CONFIG          0x00
#define INA226_REG_SHUNT_VOLTAGE   0x01
#define INA226_REG_BUS_VOLTAGE     0x02
#define INA226_REG_CALIBRATION     0x05

#define SHUNT_RESISTOR_OHM         0.01f
#define MAX_EXPECTED_CURRENT_A     2.0f
#define BATTERY_CAPACITY_MAH       2800.0f

#define CURRENT_FILTER_WINDOW      4
#define VOLTAGE_FILTER_WINDOW      4

#define NVS_NAMESPACE              "battery"
#define NVS_KEY_MAH                "consumed_mah"
#define NVS_SAVE_INTERVAL_SEC      60

#define OCV_TABLE_SIZE             21
static const float ocv_table[OCV_TABLE_SIZE][2] = {
    {9.6f, 0.05f}, {9.8f, 0.10f}, {10.0f, 0.15f}, {10.2f, 0.20f},
    {10.3f, 0.25f}, {10.4f, 0.30f}, {10.5f, 0.35f}, {10.6f, 0.40f},
    {10.7f, 0.45f}, {10.8f, 0.50f}, {10.9f, 0.55f}, {11.1f, 0.60f},
    {11.2f, 0.65f}, {11.35f, 0.70f}, {11.5f, 0.75f}, {11.7f, 0.80f},
    {11.8f, 0.85f}, {11.9f, 0.90f}, {12.0f, 0.95f}, {12.6f, 1.00f},
    {13.0f, 1.00f},
};

#define FULL_VOLTAGE_THRESHOLD     12.6f
#define FULL_VOLTAGE_DURATION      60
#define CHARGER_PRESENT_HIGH_V     12.4f
#define VOLTAGE_RISE_THRESHOLD     0.005f
#define RISE_CONFIRM_COUNT         3
#define FALL_CONFIRM_COUNT         3

#define R_LEARN_DELTA_I_MA         50.0f
#define R_FILTER_ALPHA             0.1f
#define R_DEFAULT_OHM              0.1f
#define R_VALID_MIN                0.02f
#define R_VALID_MAX                0.5f

#define OCV_IDLE_CURRENT_MA        20.0f
#define OCV_IDLE_TIME_SEC          30

#define DYNAMIC_OCV_DIFF_MAH       20.0f
#define OCV_CORRECTION_DIFF_MAH    10.0f
#define OCV_CORRECTION_JUMP_MAH    50.0f
#define SMOOTH_STEP_MAH_PER_SEC    5.0f
#define VOLTAGE_DROP_THRESHOLD     0.5f

static float consumed_mAh = 0.0f;
static float current_lsb_A = 0.0f;

static float current_buffer[CURRENT_FILTER_WINDOW];
static int current_buffer_idx = 0;
static int current_buffer_count = 0;

static float voltage_buffer[VOLTAGE_FILTER_WINDOW];
static int voltage_buffer_idx = 0;
static int voltage_buffer_count = 0;

static float prev_filtered_voltage = 0.0f;
static int rise_counter = 0;
static int fall_counter = 0;
static int stable_counter = 0;
static bool charger_online = false;

static int full_counter = 0;
static int ocv_idle_counter = 0;
static float correction_target = -1.0f;
static float voltage_5s_ago = 0.0f;
static int drop_tick = 0;

static float last_v = 0.0f;
static float last_i = 0.0f;
static float learned_R = R_DEFAULT_OHM;

static uint32_t update_count = 0;
static uint32_t last_save_update = 0;

static i2c_master_bus_handle_t battery_i2c_bus = NULL;
static i2c_master_dev_handle_t ina226_device = NULL;

static esp_err_t i2c_master_init_once(void)
{
    if (ina226_device != NULL) {
        return ESP_OK;
    }

    i2c_master_bus_config_t bus_config = {
        .i2c_port = CARE_BATTERY_I2C_PORT,
        .sda_io_num = CARE_BATTERY_SDA_GPIO,
        .scl_io_num = CARE_BATTERY_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,
        .flags = {
            .enable_internal_pullup = 1,
        },
    };
    esp_err_t ret = i2c_new_master_bus(&bus_config, &battery_i2c_bus);
    if (ret != ESP_OK) {
        return ret;
    }

    i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = INA226_ADDR,
        .scl_speed_hz = CARE_BATTERY_I2C_FREQ_HZ,
        .scl_wait_us = 0,
        .flags = {
            .disable_ack_check = 0,
        },
    };
    ret = i2c_master_bus_add_device(battery_i2c_bus, &device_config, &ina226_device);
    if (ret != ESP_OK) {
        i2c_del_master_bus(battery_i2c_bus);
        battery_i2c_bus = NULL;
    }
    return ret;
}

static esp_err_t ina226_write_reg(uint8_t reg, uint16_t value)
{
    uint8_t data[3] = {reg, (uint8_t)(value >> 8), (uint8_t)(value & 0xFF)};
    return i2c_master_transmit(ina226_device, data, sizeof(data), 100);
}

static esp_err_t ina226_read_reg(uint8_t reg, uint16_t *value)
{
    uint8_t buf[2];
    esp_err_t ret = i2c_master_transmit_receive(ina226_device, &reg, 1, buf, 2, 100);
    if (ret == ESP_OK) {
        *value = ((uint16_t)buf[0] << 8) | buf[1];
    }
    return ret;
}

static esp_err_t ina226_init(void)
{
    current_lsb_A = MAX_EXPECTED_CURRENT_A / 32768.0f;
    float cal_val = 0.00512f / (current_lsb_A * SHUNT_RESISTOR_OHM);
    uint16_t cal_reg = (uint16_t)cal_val;
    ESP_LOGI(TAG, "INA226 cal=%u current_lsb=%.6fA", cal_reg, current_lsb_A);

    esp_err_t ret = ina226_write_reg(INA226_REG_CALIBRATION, cal_reg);
    if (ret != ESP_OK) return ret;
    return ina226_write_reg(INA226_REG_CONFIG, 0x4127);
}

static esp_err_t ina226_read_current_mA(float *out_current)
{
    uint16_t raw = 0;
    esp_err_t ret = ina226_read_reg(INA226_REG_SHUNT_VOLTAGE, &raw);
    if (ret != ESP_OK) return ret;
    *out_current = (int16_t)raw * current_lsb_A * 1000.0f;
    return ESP_OK;
}

static esp_err_t ina226_read_bus_voltage_V(float *out_voltage)
{
    uint16_t raw = 0;
    esp_err_t ret = ina226_read_reg(INA226_REG_BUS_VOLTAGE, &raw);
    if (ret != ESP_OK) return ret;
    *out_voltage = raw * 0.00125f;
    return ESP_OK;
}

static float moving_average(float val, float *buf, int *idx, int *cnt, int win)
{
    buf[*idx] = val;
    *idx = (*idx + 1) % win;
    if (*cnt < win) (*cnt)++;
    float sum = 0;
    for (int i = 0; i < *cnt; i++) sum += buf[i];
    return sum / *cnt;
}

static float voltage_to_soc(float voltage)
{
    if (voltage <= ocv_table[0][0]) return ocv_table[0][1];
    if (voltage >= ocv_table[OCV_TABLE_SIZE - 1][0]) return ocv_table[OCV_TABLE_SIZE - 1][1];
    for (int i = 0; i < OCV_TABLE_SIZE - 1; i++) {
        if (voltage >= ocv_table[i][0] && voltage <= ocv_table[i + 1][0]) {
            float v1 = ocv_table[i][0], v2 = ocv_table[i + 1][0];
            float s1 = ocv_table[i][1], s2 = ocv_table[i + 1][1];
            return s1 + (s2 - s1) * (voltage - v1) / (v2 - v1);
        }
    }
    return 0.5f;
}

static void update_charger_status(float filtered_voltage)
{
    if (prev_filtered_voltage <= 0) {
        prev_filtered_voltage = filtered_voltage;
        return;
    }
    float delta = filtered_voltage - prev_filtered_voltage;

    if (delta > VOLTAGE_RISE_THRESHOLD) {
        rise_counter++;
        fall_counter = 0;
        stable_counter = 0;
    } else if (delta < -VOLTAGE_RISE_THRESHOLD) {
        fall_counter++;
        rise_counter = 0;
        stable_counter = 0;
    } else {
        stable_counter++;
    }

    if (rise_counter >= RISE_CONFIRM_COUNT) {
        charger_online = true;
        rise_counter = 0;
        stable_counter = 0;
    }
    if (fall_counter >= FALL_CONFIRM_COUNT) {
        charger_online = false;
        fall_counter = 0;
        stable_counter = 0;
    }
    if (filtered_voltage >= CHARGER_PRESENT_HIGH_V && fabsf(delta) <= VOLTAGE_RISE_THRESHOLD) {
        charger_online = true;
        stable_counter = 0;
    }
    if (filtered_voltage < 12.0f) {
        charger_online = false;
    }
    if (stable_counter > 10 && filtered_voltage < CHARGER_PRESENT_HIGH_V) {
        charger_online = false;
        stable_counter = 0;
    }
    prev_filtered_voltage = filtered_voltage;
}

static void coulomb_update(float filtered_current_mA)
{
    if (!charger_online && filtered_current_mA > 0) {
        consumed_mAh += filtered_current_mA / 3600.0f;
    }
    if (consumed_mAh < 0) consumed_mAh = 0;
    if (consumed_mAh > BATTERY_CAPACITY_MAH) consumed_mAh = BATTERY_CAPACITY_MAH;
}

static void update_internal_resistance(float filtered_v, float filtered_i)
{
    if (!charger_online && filtered_i > 0 && last_i > 0) {
        float di = fabsf(filtered_i - last_i);
        if (di > R_LEARN_DELTA_I_MA) {
            float dv = fabsf(filtered_v - last_v);
            float inst_R = dv / (di / 1000.0f);
            if (inst_R > R_VALID_MIN && inst_R < R_VALID_MAX) {
                learned_R = R_FILTER_ALPHA * inst_R + (1.0f - R_FILTER_ALPHA) * learned_R;
            }
        }
    }
    last_v = filtered_v;
    last_i = filtered_i;
}

static void nvs_save_consumed_mah(float mah)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) return;
    int32_t val = (int32_t)(mah * 1000);
    if (nvs_set_i32(handle, NVS_KEY_MAH, val) == ESP_OK) {
        nvs_commit(handle);
    }
    nvs_close(handle);
}

static float nvs_load_consumed_mah(void)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) return -1.0f;
    int32_t val = 0;
    esp_err_t err = nvs_get_i32(handle, NVS_KEY_MAH, &val);
    nvs_close(handle);
    return err == ESP_OK ? val / 1000.0f : -1.0f;
}

esp_err_t BatteryMonitor_Init(void)
{
    esp_err_t ret = i2c_master_init_once();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ret = ina226_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "INA226 init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    float saved_mah = nvs_load_consumed_mah();
    if (saved_mah >= 0) {
        consumed_mAh = saved_mah;
        ESP_LOGI(TAG, "restore used battery: %.2fmAh", consumed_mAh);
    } else {
        float init_voltage = 0.0f;
        for (int i = 0; i < 5; i++) {
            float sample = 0.0f;
            if (ina226_read_bus_voltage_V(&sample) == ESP_OK) {
                init_voltage += sample;
            }
            vTaskDelay(pdMS_TO_TICKS(200));
        }
        init_voltage /= 5.0f;
        float init_soc = voltage_to_soc(init_voltage);
        consumed_mAh = BATTERY_CAPACITY_MAH * (1.0f - init_soc);
        nvs_save_consumed_mah(consumed_mAh);
        ESP_LOGI(TAG, "first battery init: %.2fV SOC %.0f%% used %.0fmAh",
                 init_voltage, init_soc * 100, consumed_mAh);
    }

    float init_v = 0.0f;
    ret = ina226_read_bus_voltage_V(&init_v);
    if (ret != ESP_OK) return ret;
    for (int i = 0; i < VOLTAGE_FILTER_WINDOW; i++) voltage_buffer[i] = init_v;
    voltage_buffer_count = VOLTAGE_FILTER_WINDOW;
    prev_filtered_voltage = init_v;
    last_v = init_v;
    last_save_update = 0;
    update_count = 0;
    return ESP_OK;
}

esp_err_t BatteryMonitor_Update(battery_data_t *out_data)
{
    if (!out_data) return ESP_ERR_INVALID_ARG;

    float raw_v = 0.0f;
    float raw_i = 0.0f;
    esp_err_t ret = ina226_read_bus_voltage_V(&raw_v);
    if (ret != ESP_OK) return ret;
    ret = ina226_read_current_mA(&raw_i);
    if (ret != ESP_OK) return ret;

    float filtered_v = moving_average(raw_v, voltage_buffer, &voltage_buffer_idx,
                                      &voltage_buffer_count, VOLTAGE_FILTER_WINDOW);
    float filtered_i = moving_average(raw_i, current_buffer, &current_buffer_idx,
                                      &current_buffer_count, CURRENT_FILTER_WINDOW);

    update_charger_status(filtered_v);
    coulomb_update(filtered_i);
    update_internal_resistance(filtered_v, filtered_i);

    if (filtered_v >= FULL_VOLTAGE_THRESHOLD) {
        full_counter++;
        if (full_counter >= FULL_VOLTAGE_DURATION) {
            correction_target = 0.0f;
            full_counter = 0;
        }
    } else {
        full_counter = 0;
    }

    if (voltage_5s_ago > 0 && !charger_online) {
        float drop = voltage_5s_ago - filtered_v;
        if (drop > VOLTAGE_DROP_THRESHOLD) {
            float soc_ocv = voltage_to_soc(filtered_v);
            correction_target = BATTERY_CAPACITY_MAH * (1.0f - soc_ocv);
            ocv_idle_counter = 0;
        }
    }

    if (correction_target < 0 && !charger_online && filtered_i > 0) {
        float est_ocv = filtered_v + (filtered_i / 1000.0f) * learned_R;
        float dyn_soc = voltage_to_soc(est_ocv);
        float target_mah = BATTERY_CAPACITY_MAH * (1.0f - dyn_soc);
        if (fabsf(target_mah - consumed_mAh) > DYNAMIC_OCV_DIFF_MAH) {
            correction_target = target_mah;
        }
    }

    if (correction_target < 0 && !charger_online && fabsf(filtered_i) < OCV_IDLE_CURRENT_MA) {
        ocv_idle_counter++;
        if (ocv_idle_counter >= OCV_IDLE_TIME_SEC) {
            float ocv_soc = voltage_to_soc(filtered_v);
            float target_mah = BATTERY_CAPACITY_MAH * (1.0f - ocv_soc);
            if (fabsf(target_mah - consumed_mAh) > OCV_CORRECTION_DIFF_MAH) {
                correction_target = target_mah;
            }
            ocv_idle_counter = 0;
        }
    } else {
        ocv_idle_counter = 0;
    }

    if (correction_target >= 0.0f) {
        float diff = correction_target - consumed_mAh;
        if (fabsf(diff) < SMOOTH_STEP_MAH_PER_SEC * 1.1f) {
            consumed_mAh = correction_target;
            correction_target = -1.0f;
        } else if (fabsf(diff) > OCV_CORRECTION_JUMP_MAH) {
            consumed_mAh = correction_target;
            correction_target = -1.0f;
        } else {
            consumed_mAh += diff > 0 ? SMOOTH_STEP_MAH_PER_SEC : -SMOOTH_STEP_MAH_PER_SEC;
        }
        if (consumed_mAh < 0) consumed_mAh = 0;
        if (consumed_mAh > BATTERY_CAPACITY_MAH) consumed_mAh = BATTERY_CAPACITY_MAH;
    }

    float soc = (1.0f - consumed_mAh / BATTERY_CAPACITY_MAH) * 100.0f;
    if (soc < 0) soc = 0;
    if (soc > 100) soc = 100;

    update_count++;
    if (update_count - last_save_update >= NVS_SAVE_INTERVAL_SEC) {
        last_save_update = update_count;
        nvs_save_consumed_mah(consumed_mAh);
    }

    drop_tick++;
    if (drop_tick >= 5) {
        voltage_5s_ago = filtered_v;
        drop_tick = 0;
    }

    out_data->voltage_v = filtered_v;
    out_data->current_ma = filtered_i;
    out_data->used_mah = consumed_mAh;
    out_data->remaining_pct = soc;
    out_data->internal_resistance_ohm = learned_R;
    out_data->charging = charger_online;

    ESP_LOGI(TAG, "voltage=%.2fV current=%.1fmA used=%.1fmAh remaining=%.1f%% R=%.3fohm",
             filtered_v, filtered_i, consumed_mAh, soc, learned_R);
    return ESP_OK;
}
