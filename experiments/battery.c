#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_client.h"

static const char *TAG = "COULOMB";

/* ========== 硬件配置 ========== */
#define I2C_MASTER_SCL_IO          9          // SCL (ESP32-S3)
#define I2C_MASTER_SDA_IO          8          // SDA (ESP32-S3)
#define I2C_MASTER_NUM             I2C_NUM_0
#define I2C_MASTER_FREQ_HZ         400000

#define INA226_ADDR                0x40        // 模块地址

/* ========== 云端上传配置 ========== */
#define WIFI_SSID                  "YOUR_WIFI_SSID"
#define WIFI_PASSWORD              "YOUR_WIFI_PASSWORD"
#define DEVICE_ID                  "battery-01"
#define DEVICE_TOKEN               "REPLACE_WITH_DEVICE_TOKEN"
#define PLATFORM_URL               "http://platform.example:9000/api/telemetry"
#define HTTP_TIMEOUT_MS            3000
#define UPLOAD_INTERVAL_SEC        5
#define WIFI_CONNECTED_BIT         BIT0

#define SHUNT_RESISTOR_OHM         0.01f      // 采样电阻 10mΩ
#define MAX_EXPECTED_CURRENT_A     2.0f       // 最大期望电流（A）

#define BATTERY_CAPACITY_MAH       2800.0f    // 电池总容量（mAh）

/* ========== 滤波参数 ========== */
#define CURRENT_FILTER_WINDOW      4          // 电流滑动平均窗口
#define VOLTAGE_FILTER_WINDOW      4          // 电压滑动平均窗口

/* ========== NVS 存储 ========== */
#define NVS_NAMESPACE              "battery"
#define NVS_KEY_MAH                "consumed_mah"
#define NVS_SAVE_INTERVAL_SEC      60         // 每60秒保存一次

/* ========== INA226 寄存器 ========== */
#define INA226_REG_CONFIG          0x00
#define INA226_REG_SHUNT_VOLTAGE   0x01
#define INA226_REG_BUS_VOLTAGE     0x02
#define INA226_REG_CALIBRATION     0x05

/* ========== OCV-SOC 查表（请替换为真实数据） ========== */
#define OCV_TABLE_SIZE             21
static const float ocv_table[OCV_TABLE_SIZE][2] = {
    {9.6f, 0.05f},
    {9.8f, 0.10f},
    {10.0f, 0.15f},
    {10.2f, 0.20f},
    {10.3f, 0.25f},
    {10.4f, 0.30f},
    {10.5f, 0.35f},
    {10.6f, 0.40f},
    {10.7f, 0.45f},
    {10.8f, 0.50f},
    {10.9f, 0.55f},
    {11.1f, 0.60f},
    {11.2f, 0.65f},
    {11.35f, 0.70f},
    {11.5f, 0.75f},
    {11.7f, 0.80f},
    {11.8f, 0.85f},
    {11.9f, 0.90f},
    {12.0f, 0.95f},
    {12.6f, 1.00f},
    {13.0f, 1.00f}
};

/* ========== 充电与修正参数 ========== */
#define FULL_VOLTAGE_THRESHOLD     12.6f      // 满电电压阈值
#define FULL_VOLTAGE_DURATION      60         // 电压高于阈值的持续秒数，触发充满校准
#define CHARGER_PRESENT_HIGH_V     12.4f      // 高电压区判断充电器在线
#define VOLTAGE_RISE_THRESHOLD     0.005f     // 电压上升阈值 (5mV/秒)
#define RISE_CONFIRM_COUNT         3          // 连续上升秒数确认充电器在线
#define FALL_CONFIRM_COUNT         3          // 连续下降秒数确认充电器离线

// 动态OCV与静置备用
#define R_LEARN_DELTA_I_MA         50.0f      // 电流变化阈值，触发内阻学习 (mA)
#define R_FILTER_ALPHA             0.1f       // 内阻学习平滑系数
#define R_DEFAULT_OHM              0.1f       // 默认内阻 (Ω)
#define R_VALID_MIN                0.02f      // 合理内阻下限
#define R_VALID_MAX                0.5f       // 合理内阻上限

#define OCV_IDLE_CURRENT_MA        20.0f      // 静置电流阈值（mA），作为动态修正的补充
#define OCV_IDLE_TIME_SEC          30         // 静置持续时间，触发OCV校准（辅助）

#define DYNAMIC_OCV_DIFF_MAH       20.0f      // 动态OCV与库仑计偏差超过此值才修正
#define OCV_CORRECTION_DIFF_MAH    10.0f      // 静置校准偏差阈值
#define OCV_CORRECTION_JUMP_MAH    50.0f      // 偏差超过此值直接跳变
#define SMOOTH_STEP_MAH_PER_SEC    5.0f       // 平滑修正速度（mAh/秒）
#define VOLTAGE_DROP_THRESHOLD     0.5f       // 电压骤降阈值（V）

/* ========== 全局变量 ========== */
static float consumed_mAh = 0.0f;               // 已消耗容量
static float current_lsb_A = 0.0f;              // 电流分辨率 (A/bit)

static float current_buffer[CURRENT_FILTER_WINDOW];
static int current_buffer_idx = 0;
static int current_buffer_count = 0;

static float voltage_buffer[VOLTAGE_FILTER_WINDOW];
static int voltage_buffer_idx = 0;
static int voltage_buffer_count = 0;

// 充电器在线检测
static float prev_filtered_voltage = 0.0f;
static int rise_counter = 0;
static int fall_counter = 0;
static int stable_counter = 0;
static bool charger_online = false;

// 校正
static int full_counter = 0;                    // 满电持续秒数
static int ocv_idle_counter = 0;               // 静置持续秒数（辅助）
static float correction_target = -1.0f;         // 目标消耗值（-1表示无任务）
static float voltage_5s_ago = 0.0f;             // 5秒前电压，用于骤降检测

// 内阻自学习（方案2核心）
static float last_v = 0.0f;
static float last_i = 0.0f;
static float learned_R = R_DEFAULT_OHM;         // 学习到的内阻，初始默认值
static EventGroupHandle_t wifi_event_group;

static void wifi_init_sta(void);
static int get_wifi_rssi(void);
static bool upload_battery_telemetry(float voltage_v, float current_ma, float used_mah,
                                     float remaining_pct, float internal_resistance_ohm,
                                     bool charging);

/* ==================== I2C 驱动 ==================== */
static void i2c_master_init(void) {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_MASTER_NUM, &conf));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0));
}

static esp_err_t ina226_write_reg(uint8_t reg, uint16_t value) {
    uint8_t data[3] = {reg, (uint8_t)(value >> 8), (uint8_t)(value & 0xFF)};
    return i2c_master_write_to_device(I2C_MASTER_NUM, INA226_ADDR, data, sizeof(data), pdMS_TO_TICKS(100));
}

static esp_err_t ina226_read_reg(uint8_t reg, uint16_t *value) {
    uint8_t buf[2];
    esp_err_t ret = i2c_master_write_read_device(I2C_MASTER_NUM, INA226_ADDR, &reg, 1, buf, 2, pdMS_TO_TICKS(100));
    if (ret == ESP_OK) *value = ((uint16_t)buf[0] << 8) | buf[1];
    return ret;
}

/* ==================== INA226 初始化 ==================== */
static void ina226_init(void) {
    current_lsb_A = MAX_EXPECTED_CURRENT_A / 32768.0f;
    float cal_val = 0.00512f / (current_lsb_A * SHUNT_RESISTOR_OHM);
    uint16_t cal_reg = (uint16_t)cal_val;
    ESP_LOGI(TAG, "校准值: %u (Current LSB = %.6f A)", cal_reg, current_lsb_A);
    ESP_ERROR_CHECK(ina226_write_reg(INA226_REG_CALIBRATION, cal_reg));
    uint16_t config = 0x4127;
    ESP_ERROR_CHECK(ina226_write_reg(INA226_REG_CONFIG, config));
}

static float ina226_read_current_mA(void) {
    uint16_t raw;
    if (ina226_read_reg(INA226_REG_SHUNT_VOLTAGE, &raw) != ESP_OK) return 0.0f;
    return (int16_t)raw * current_lsb_A * 1000.0f;
}

static float ina226_read_bus_voltage_V(void) {
    uint16_t raw;
    if (ina226_read_reg(INA226_REG_BUS_VOLTAGE, &raw) != ESP_OK) return 0.0f;
    return raw * 0.00125f;
}

/* ==================== 滑动平均滤波 ==================== */
static float moving_average(float val, float *buf, int *idx, int *cnt, int win) {
    buf[*idx] = val;
    *idx = (*idx + 1) % win;
    if (*cnt < win) (*cnt)++;
    float sum = 0;
    for (int i = 0; i < *cnt; i++) sum += buf[i];
    return sum / *cnt;
}

/* ==================== OCV → SOC 查表（线性插值） ==================== */
static float voltage_to_soc(float voltage) {
    if (voltage <= ocv_table[0][0]) return ocv_table[0][1];
    if (voltage >= ocv_table[OCV_TABLE_SIZE-1][0]) return ocv_table[OCV_TABLE_SIZE-1][1];
    for (int i = 0; i < OCV_TABLE_SIZE-1; i++) {
        if (voltage >= ocv_table[i][0] && voltage <= ocv_table[i+1][0]) {
            float v1 = ocv_table[i][0], v2 = ocv_table[i+1][0];
            float s1 = ocv_table[i][1], s2 = ocv_table[i+1][1];
            return s1 + (s2 - s1) * (voltage - v1) / (v2 - v1);
        }
    }
    return 0.5f;
}

/* ==================== 充电器在线检测 ==================== */
static void update_charger_status(float filtered_voltage) {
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

    // 高电压且稳定，也认为充电器在线（恒压阶段）
    if (filtered_voltage >= CHARGER_PRESENT_HIGH_V && fabsf(delta) <= VOLTAGE_RISE_THRESHOLD) {
        charger_online = true;
        stable_counter = 0;
    }

    // 电压低于12V强制退出
    if (filtered_voltage < 12.0f) {
        charger_online = false;
    }

    // 电压长时间稳定且低于高电压阈值，认为充电器离线
    if (stable_counter > 10 && filtered_voltage < CHARGER_PRESENT_HIGH_V) {
        charger_online = false;
        stable_counter = 0;
    }

    prev_filtered_voltage = filtered_voltage;
}

/* ==================== 库仑计更新（每秒调用） ==================== */
static void coulomb_update(float filtered_current_mA) {
    if (!charger_online && filtered_current_mA > 0) {
        float dmAh = filtered_current_mA / 3600.0f;
        consumed_mAh += dmAh;
    }
    if (consumed_mAh < 0) consumed_mAh = 0;
    if (consumed_mAh > BATTERY_CAPACITY_MAH) consumed_mAh = BATTERY_CAPACITY_MAH;
}

/* ==================== 内阻自学习（方案2） ==================== */
static void update_internal_resistance(float filtered_v, float filtered_i) {
    if (!charger_online && filtered_i > 0 && last_i > 0) {
        float di = fabsf(filtered_i - last_i);
        if (di > R_LEARN_DELTA_I_MA) {
            float dv = fabsf(filtered_v - last_v);
            float inst_R = dv / (di / 1000.0f);  // mA→A
            if (inst_R > R_VALID_MIN && inst_R < R_VALID_MAX) {
                // 一阶低通滤波更新内阻
                learned_R = R_FILTER_ALPHA * inst_R + (1.0f - R_FILTER_ALPHA) * learned_R;
                ESP_LOGD(TAG, "内阻学习: %.3f Ω", learned_R);
            }
        }
    }
    last_v = filtered_v;
    last_i = filtered_i;
}

/* ==================== NVS 存储 ==================== */
static void nvs_save_consumed_mah(float mah) {
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) return;
    int32_t val = (int32_t)(mah * 1000);
    if (nvs_set_i32(handle, NVS_KEY_MAH, val) == ESP_OK) nvs_commit(handle);
    nvs_close(handle);
}

static float nvs_load_consumed_mah(void) {
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) return -1.0f;
    int32_t val = 0;
    esp_err_t err = nvs_get_i32(handle, NVS_KEY_MAH, &val);
    nvs_close(handle);
    if (err == ESP_OK) return val / 1000.0f;
    return -1.0f; // 无历史数据
}

/* ==================== 主程序 ==================== */
void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGE(TAG, "NVS error, erase manually");
    }
    ESP_ERROR_CHECK(ret);

    wifi_init_sta();
    i2c_master_init();
    ina226_init();

    // 加载历史消耗量
    float saved_mah = nvs_load_consumed_mah();
    if (saved_mah >= 0) {
        consumed_mAh = saved_mah;
        ESP_LOGI(TAG, "从NVS恢复已用电量: %.2f mAh", consumed_mAh);
    } else {
        // 首次运行，多次采样电压取平均
        float init_voltage = 0.0f;
        for (int i = 0; i < 5; i++) {
            init_voltage += ina226_read_bus_voltage_V();
            vTaskDelay(pdMS_TO_TICKS(200));
        }
        init_voltage /= 5.0f;
        float init_soc = voltage_to_soc(init_voltage);
        consumed_mAh = BATTERY_CAPACITY_MAH * (1.0f - init_soc);
        ESP_LOGI(TAG, "首次运行，电压%.2fV → SOC≈%.0f%%，已用容量%.0fmAh",
                 init_voltage, init_soc*100, consumed_mAh);
        nvs_save_consumed_mah(consumed_mAh);
    }

    // 初始化电压滤波器
    float init_v = ina226_read_bus_voltage_V();
    for (int i = 0; i < VOLTAGE_FILTER_WINDOW; i++) voltage_buffer[i] = init_v;
    voltage_buffer_count = VOLTAGE_FILTER_WINDOW;
    prev_filtered_voltage = init_v;
    last_v = init_v; // 为内阻学习准备

    TickType_t last_wake = xTaskGetTickCount();
    TickType_t last_save = last_wake;
    TickType_t last_upload = last_wake;

    while (1) {
        // 1. 读取并滤波
        float raw_v = ina226_read_bus_voltage_V();
        float filtered_v = moving_average(raw_v, voltage_buffer, &voltage_buffer_idx,
                                          &voltage_buffer_count, VOLTAGE_FILTER_WINDOW);

        float raw_i = ina226_read_current_mA();
        float filtered_i = moving_average(raw_i, current_buffer, &current_buffer_idx,
                                          &current_buffer_count, CURRENT_FILTER_WINDOW);

        // 2. 更新充电器在线状态
        update_charger_status(filtered_v);

        // 3. 库仑计累加（放电时）
        coulomb_update(filtered_i);

        // 4. 内阻自学习（方案2核心）
        update_internal_resistance(filtered_v, filtered_i);

        /*
         * SOC 校准优先级（从高到低）：
         * [L1] 充满校准：电压 ≥ 12.6V 持续 60s → 清零
         * [L2] 骤降检测：5秒内电压骤降 > 0.5V → 立即OCV修正
         * [DYN] 动态OCV修正（方案2）：实时用负载电压+内阻补偿查表，持续修正
         * [AUX] 静置校准（辅助）：电流 < 20mA 持续 30s，备用
         */

        // [L1] 充满校准
        if (filtered_v >= FULL_VOLTAGE_THRESHOLD) {
            full_counter++;
            if (full_counter >= FULL_VOLTAGE_DURATION) {
                correction_target = 0.0f;
                full_counter = 0;
                ESP_LOGI(TAG, "[L1] 电池已充满，清零");
            }
        } else {
            full_counter = 0;
        }

        // [L2] 电压骤降检测
        if (voltage_5s_ago > 0 && !charger_online) {
            float drop = voltage_5s_ago - filtered_v;
            if (drop > VOLTAGE_DROP_THRESHOLD) {
                float soc_ocv = voltage_to_soc(filtered_v);
                float target_mah = BATTERY_CAPACITY_MAH * (1.0f - soc_ocv);
                ESP_LOGI(TAG, "[L2] 骤降%.2fV，立即OCV校准 → SOC≈%.0f%%", drop, soc_ocv*100);
                correction_target = target_mah;
                ocv_idle_counter = 0; // 重置静置计数
            }
        }

        // [DYN] 动态OCV修正（方案2，实时）
        // 仅在无更高优先级任务、充电器不在线、且有放电电流时执行
        if (correction_target < 0 && !charger_online && filtered_i > 0) {
            float est_ocv = filtered_v + (filtered_i / 1000.0f) * learned_R;
            float dyn_soc = voltage_to_soc(est_ocv);
            float target_mah = BATTERY_CAPACITY_MAH * (1.0f - dyn_soc);
            if (fabsf(target_mah - consumed_mAh) > DYNAMIC_OCV_DIFF_MAH) {
                correction_target = target_mah;
                ESP_LOGD(TAG, "[DYN] 动态OCV修正：补偿电压%.2fV，SOC≈%.0f%%，目标%.0fmAh",
                         est_ocv, dyn_soc*100, target_mah);
            }
        }

        // [AUX] 静置校准（辅助，只在电流极小时使用，可弥补动态无法覆盖的深夜静置）
        if (correction_target < 0 && !charger_online && fabsf(filtered_i) < OCV_IDLE_CURRENT_MA) {
            ocv_idle_counter++;
            if (ocv_idle_counter >= OCV_IDLE_TIME_SEC) {
                float ocv_soc = voltage_to_soc(filtered_v);
                float target_mah = BATTERY_CAPACITY_MAH * (1.0f - ocv_soc);
                if (fabsf(target_mah - consumed_mAh) > OCV_CORRECTION_DIFF_MAH) {
                    correction_target = target_mah;
                    ESP_LOGI(TAG, "[AUX] 静置OCV校准：电压%.2fV → SOC≈%.0f%%", filtered_v, ocv_soc*100);
                }
                ocv_idle_counter = 0;
            }
        } else {
            ocv_idle_counter = 0;
        }

        // 执行修正：偏差 > 50mAh 直接跳变，否则平滑逼近
        if (correction_target >= 0.0f) {
            float diff = correction_target - consumed_mAh;
            if (fabsf(diff) < SMOOTH_STEP_MAH_PER_SEC * 1.1f) {
                consumed_mAh = correction_target;
                correction_target = -1.0f;
            } else if (fabsf(diff) > OCV_CORRECTION_JUMP_MAH) {
                ESP_LOGI(TAG, "偏差%.0fmAh 过大，直接跳变至%.0fmAh", diff, correction_target);
                consumed_mAh = correction_target;
                correction_target = -1.0f;
            } else {
                if (diff > 0) consumed_mAh += SMOOTH_STEP_MAH_PER_SEC;
                else          consumed_mAh -= SMOOTH_STEP_MAH_PER_SEC;
            }
            if (consumed_mAh < 0) consumed_mAh = 0;
            if (consumed_mAh > BATTERY_CAPACITY_MAH) consumed_mAh = BATTERY_CAPACITY_MAH;
        }

        // 计算 SOC
        float soc = (1.0f - consumed_mAh / BATTERY_CAPACITY_MAH) * 100.0f;
        if (soc < 0) soc = 0;
        if (soc > 100) soc = 100;

        // 串口输出
        ESP_LOGI(TAG, "电压:%.2fV  电流:%.1fmA  已用:%.1fmAh  剩余:%.1f%%%s  内阻:%.3fΩ",
                 filtered_v, filtered_i, consumed_mAh, soc,
                 charger_online ? " [充电中]" : "", learned_R);

        if (xTaskGetTickCount() - last_upload >= pdMS_TO_TICKS(UPLOAD_INTERVAL_SEC * 1000)) {
            last_upload = xTaskGetTickCount();
            upload_battery_telemetry(filtered_v, filtered_i, consumed_mAh, soc, learned_R, charger_online);
        }

        // 定期保存
        if (xTaskGetTickCount() - last_save >= pdMS_TO_TICKS(NVS_SAVE_INTERVAL_SEC * 1000)) {
            last_save = xTaskGetTickCount();
            nvs_save_consumed_mah(consumed_mAh);
            ESP_LOGD(TAG, "电量已保存");
        }

        // 每5秒记录电压用于骤降检测
        static int drop_tick = 0;
        drop_tick++;
        if (drop_tick >= 5) {
            voltage_5s_ago = filtered_v;
            drop_tick = 0;
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1000));
    }
}

/* ==================== WiFi 与云端上传 ==================== */
static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(wifi_event_group, WIFI_CONNECTED_BIT);
        esp_wifi_connect();
        ESP_LOGW(TAG, "WiFi disconnected, reconnecting...");
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_BIT);
        ESP_LOGI(TAG, "WiFi connected");
    }
}

static void wifi_init_sta(void) {
    wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    wifi_config_t wifi_config = {0};
    strncpy((char *)wifi_config.sta.ssid, WIFI_SSID, sizeof(wifi_config.sta.ssid) - 1);
    strncpy((char *)wifi_config.sta.password, WIFI_PASSWORD, sizeof(wifi_config.sta.password) - 1);
    wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
}

static int get_wifi_rssi(void) {
    wifi_ap_record_t ap_info;
    if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
        return ap_info.rssi;
    }
    return 0;
}

static bool upload_battery_telemetry(float voltage_v, float current_ma, float used_mah,
                                     float remaining_pct, float internal_resistance_ohm,
                                     bool charging) {
    if ((xEventGroupGetBits(wifi_event_group) & WIFI_CONNECTED_BIT) == 0) {
        ESP_LOGW(TAG, "Skip battery upload: WiFi not connected");
        return false;
    }

    const unsigned long uptime_ms = (unsigned long)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    char body[512];
    snprintf(
        body,
        sizeof(body),
        "{\"device_id\":\"%s\",\"role\":\"battery_monitor\",\"display_name\":\"Battery Monitor\",\"online\":true,"
        "\"telemetry\":{\"battery_voltage\":%.2f,\"battery_current_ma\":%.1f,"
        "\"battery_used_mah\":%.1f,\"battery_remaining_pct\":%.1f,"
        "\"battery_internal_resistance_ohm\":%.3f,\"battery_charging\":%s,"
        "\"rssi\":%d,\"uptime_ms\":%lu}}",
        DEVICE_ID,
        voltage_v,
        current_ma,
        used_mah,
        remaining_pct,
        internal_resistance_ohm,
        charging ? "true" : "false",
        get_wifi_rssi(),
        uptime_ms);

    esp_http_client_config_t config = {
        .url = PLATFORM_URL,
        .method = HTTP_METHOD_POST,
        .timeout_ms = HTTP_TIMEOUT_MS,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) {
        ESP_LOGE(TAG, "HTTP client init failed");
        return false;
    }

    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "X-ASDUN-Device-Id", DEVICE_ID);
    if (strlen(DEVICE_TOKEN) > 0) {
        esp_http_client_set_header(client, "X-ASDUN-Device-Token", DEVICE_TOKEN);
    }
    esp_http_client_set_post_field(client, body, strlen(body));

    esp_err_t err = esp_http_client_perform(client);
    int status_code = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    if (err == ESP_OK && status_code >= 200 && status_code < 300) {
        ESP_LOGI(TAG, "Battery telemetry uploaded: HTTP %d", status_code);
        return true;
    }
    ESP_LOGW(TAG, "Battery upload failed: err=%s HTTP=%d", esp_err_to_name(err), status_code);
    return false;
}
