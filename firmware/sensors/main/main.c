#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bsp_battery.h"
#include "bsp_DHT11.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static const char *TAG = "DHT11_PLATFORM";

#define FILTER_ALPHA 0.3f
#define READ_INTERVAL_MS 2000

#define UART_NUM UART_NUM_1
#define TX_PIN GPIO_NUM_17
#define RX_PIN GPIO_NUM_16
#define BAUD_RATE 9600
#define BUF_SIZE 1024

// Change these before flashing.
#define WIFI_SSID "YOUR_WIFI_SSID"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"

#define DEVICE_ID "esp32-01"
#define DEVICE_TOKEN "REPLACE_WITH_DEVICE_TOKEN"
#define BATTERY_DEVICE_ID "battery-01"
#define BATTERY_DEVICE_TOKEN "REPLACE_WITH_DEVICE_TOKEN"
#define PLATFORM_URL "http://platform.example:9000/api/telemetry"
#define HTTP_TIMEOUT_MS 5000
#define POST_INTERVAL_MS 5000
#define BATTERY_POST_INTERVAL_MS 5000
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_SCAN_AP_LIMIT 10
#define DHT11_MAX_CONSECUTIVE_FAILURES 3

static float smooth_humidity = 0.0f;
static float smooth_temp = 0.0f;
static DHT11_Data_TypeDef dht11_data;
static EventGroupHandle_t wifi_event_group;
static int64_t last_post_ms = 0;
static bool has_valid_dht11_reading = false;
static bool wifi_scan_task_running = false;
static uint8_t wifi_no_ap_count = 0;
static uint8_t dht11_fail_count = 0;
static uint32_t telemetry_interval_ms = POST_INTERVAL_MS;

static bool post_telemetry(float temp, float humi);
static bool post_battery_telemetry(const battery_data_t *data);
static void battery_monitor_task(void *arg);

static float smooth_filter(float new_val, float last_val)
{
    return last_val + FILTER_ALPHA * (new_val - last_val);
}

static const char *wifi_disconnect_reason_to_str(uint8_t reason)
{
    switch (reason) {
    case WIFI_REASON_AUTH_EXPIRE:
        return "auth expire";
    case WIFI_REASON_AUTH_LEAVE:
        return "auth leave";
    case WIFI_REASON_ASSOC_EXPIRE:
        return "assoc expire";
    case WIFI_REASON_ASSOC_TOOMANY:
        return "assoc too many";
    case WIFI_REASON_NOT_AUTHED:
        return "not authed";
    case WIFI_REASON_NOT_ASSOCED:
        return "not assoced";
    case WIFI_REASON_ASSOC_LEAVE:
        return "assoc leave";
    case WIFI_REASON_ASSOC_NOT_AUTHED:
        return "assoc not authed";
    case WIFI_REASON_DISASSOC_PWRCAP_BAD:
        return "bad power capability";
    case WIFI_REASON_DISASSOC_SUPCHAN_BAD:
        return "bad supported channel";
    case WIFI_REASON_BSS_TRANSITION_DISASSOC:
        return "bss transition disassoc";
    case WIFI_REASON_IE_INVALID:
        return "invalid ie";
    case WIFI_REASON_MIC_FAILURE:
        return "mic failure";
    case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
        return "4-way handshake timeout";
    case WIFI_REASON_GROUP_KEY_UPDATE_TIMEOUT:
        return "group key update timeout";
    case WIFI_REASON_IE_IN_4WAY_DIFFERS:
        return "ie in 4-way differs";
    case WIFI_REASON_GROUP_CIPHER_INVALID:
        return "group cipher invalid";
    case WIFI_REASON_PAIRWISE_CIPHER_INVALID:
        return "pairwise cipher invalid";
    case WIFI_REASON_AKMP_INVALID:
        return "akmp invalid";
    case WIFI_REASON_UNSUPP_RSN_IE_VERSION:
        return "unsupported rsn ie version";
    case WIFI_REASON_INVALID_RSN_IE_CAP:
        return "invalid rsn ie cap";
    case WIFI_REASON_802_1X_AUTH_FAILED:
        return "802.1x auth failed";
    case WIFI_REASON_CIPHER_SUITE_REJECTED:
        return "cipher suite rejected";
    case WIFI_REASON_BEACON_TIMEOUT:
        return "beacon timeout";
    case WIFI_REASON_NO_AP_FOUND:
        return "no ap found";
    case WIFI_REASON_AUTH_FAIL:
        return "auth fail";
    case WIFI_REASON_ASSOC_FAIL:
        return "assoc fail";
    case WIFI_REASON_HANDSHAKE_TIMEOUT:
        return "handshake timeout";
    case WIFI_REASON_CONNECTION_FAIL:
        return "connection fail";
    case WIFI_REASON_AP_TSF_RESET:
        return "ap tsf reset";
    case WIFI_REASON_ROAMING:
        return "roaming";
    default:
        return "unknown";
    }
}

static const char *wifi_authmode_to_str(wifi_auth_mode_t authmode)
{
    switch (authmode) {
    case WIFI_AUTH_OPEN:
        return "OPEN";
    case WIFI_AUTH_WEP:
        return "WEP";
    case WIFI_AUTH_WPA_PSK:
        return "WPA";
    case WIFI_AUTH_WPA2_PSK:
        return "WPA2";
    case WIFI_AUTH_WPA_WPA2_PSK:
        return "WPA/WPA2";
    case WIFI_AUTH_WPA2_ENTERPRISE:
        return "WPA2-ENT";
    case WIFI_AUTH_WPA3_PSK:
        return "WPA3";
    case WIFI_AUTH_WPA2_WPA3_PSK:
        return "WPA2/WPA3";
    default:
        return "UNKNOWN";
    }
}

static void wifi_scan_task(void *arg)
{
    (void)arg;

    wifi_scan_config_t scan_config = {
        .ssid = NULL,
        .bssid = NULL,
        .channel = 0,
        .show_hidden = true,
    };
    wifi_ap_record_t ap_records[WIFI_SCAN_AP_LIMIT] = {0};
    uint16_t ap_count = WIFI_SCAN_AP_LIMIT;

    ESP_LOGW(TAG, "Target Wi-Fi \"%s\" was not found. Scanning nearby 2.4GHz APs...", WIFI_SSID);

    esp_err_t err = esp_wifi_scan_start(&scan_config, true);
    if (err == ESP_OK) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_scan_get_ap_records(&ap_count, ap_records));
        ESP_LOGW(TAG, "Nearby AP count shown: %u", ap_count);
        for (uint16_t i = 0; i < ap_count; i++) {
            ESP_LOGW(TAG,
                     "AP[%u]: ssid=\"%s\" rssi=%d channel=%u auth=%s",
                     i,
                     (const char *)ap_records[i].ssid,
                     ap_records[i].rssi,
                     ap_records[i].primary,
                     wifi_authmode_to_str(ap_records[i].authmode));
        }
    } else {
        ESP_LOGW(TAG, "Wi-Fi scan failed: %s", esp_err_to_name(err));
    }

    wifi_scan_task_running = false;
    esp_wifi_connect();
    vTaskDelete(NULL);
}

static void uart_init_for_tjc(void)
{
    uart_config_t uart_cfg = {
        .baud_rate = BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_param_config(UART_NUM, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM, TX_PIN, RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM, BUF_SIZE, 0, 0, NULL, 0));
    ESP_LOGI(TAG, "UART1 ready for TJC screen");
}

static void send_to_tjc_screen(float temp, float humi)
{
    char buf[64];

    snprintf(buf, sizeof(buf), "test.t0.txt=\"%.1f\"\xff\xff\xff", temp);
    uart_write_bytes(UART_NUM, buf, strlen(buf));
    vTaskDelay(pdMS_TO_TICKS(10));

    snprintf(buf, sizeof(buf), "test.t1.txt=\"%.1f\"\xff\xff\xff", humi);
    uart_write_bytes(UART_NUM, buf, strlen(buf));
}

static void send_invalid_to_tjc_screen(void)
{
    const char *temp_cmd = "test.t0.txt=\"--\"\xff\xff\xff";
    const char *humi_cmd = "test.t1.txt=\"--\"\xff\xff\xff";

    uart_write_bytes(UART_NUM, temp_cmd, strlen(temp_cmd));
    vTaskDelay(pdMS_TO_TICKS(10));
    uart_write_bytes(UART_NUM, humi_cmd, strlen(humi_cmd));
}

static bool is_plausible_dht11_reading(const DHT11_Data_TypeDef *data)
{
    return data->temperature >= 0.0f && data->temperature <= 50.0f &&
           data->humidity >= 20.0f && data->humidity <= 90.0f;
}

static void handle_valid_dht11_reading(void)
{
    dht11_fail_count = 0;

    if (has_valid_dht11_reading) {
        smooth_temp = smooth_filter(dht11_data.temperature, smooth_temp);
        smooth_humidity = smooth_filter(dht11_data.humidity, smooth_humidity);
    } else {
        smooth_temp = dht11_data.temperature;
        smooth_humidity = dht11_data.humidity;
        has_valid_dht11_reading = true;
    }

    send_to_tjc_screen(smooth_temp, smooth_humidity);

    int64_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    if (now_ms - last_post_ms >= telemetry_interval_ms) {
        last_post_ms = now_ms;
        post_telemetry(smooth_temp, smooth_humidity);
    }

    ESP_LOGI(TAG, "temperature=%.1f humidity=%.1f screen=sent", smooth_temp, smooth_humidity);
}

static void handle_failed_dht11_reading(void)
{
    if (dht11_fail_count < UINT8_MAX) {
        dht11_fail_count++;
    }

    ESP_LOGW(TAG, "DHT11 read failed (%u), keeping previous values", dht11_fail_count);

    if (dht11_fail_count >= DHT11_MAX_CONSECUTIVE_FAILURES && has_valid_dht11_reading) {
        has_valid_dht11_reading = false;
        send_invalid_to_tjc_screen();
        ESP_LOGW(TAG, "DHT11 offline, screen values cleared");
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)arg;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *event = (wifi_event_sta_disconnected_t *)event_data;
        xEventGroupClearBits(wifi_event_group, WIFI_CONNECTED_BIT);
        ESP_LOGW(TAG,
                 "Wi-Fi disconnected: reason=%u (%s), reconnecting...",
                 event->reason,
                 wifi_disconnect_reason_to_str(event->reason));
        if (event->reason == WIFI_REASON_NO_AP_FOUND) {
            wifi_no_ap_count++;
            if (wifi_no_ap_count >= 3 && !wifi_scan_task_running) {
                wifi_no_ap_count = 0;
                wifi_scan_task_running = true;
                xTaskCreate(wifi_scan_task, "wifi_scan_task", 4096, NULL, 4, NULL);
                return;
            }
        } else {
            wifi_no_ap_count = 0;
        }
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        wifi_no_ap_count = 0;
        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_BIT);
        ESP_LOGI(TAG, "Wi-Fi connected, IP: " IPSTR, IP2STR(&event->ip_info.ip));
    }
}

static void wifi_init_sta(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASSWORD,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "Wi-Fi connecting to %s...", WIFI_SSID);
}

static int get_wifi_rssi(void)
{
    wifi_ap_record_t ap_info;
    if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
        return ap_info.rssi;
    }
    return 0;
}

static bool read_dht11_once(void)
{
    if (DHT11_Read_TempAndHumidity(&dht11_data) != SUCCESS || !is_plausible_dht11_reading(&dht11_data)) {
        handle_failed_dht11_reading();
        return false;
    }
    handle_valid_dht11_reading();
    return true;
}

static bool post_telemetry(float temp, float humi)
{
    if ((xEventGroupGetBits(wifi_event_group) & WIFI_CONNECTED_BIT) == 0) {
        ESP_LOGW(TAG, "Skip telemetry: Wi-Fi not connected");
        return false;
    }

    const unsigned long uptime_ms = (unsigned long)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    char body[384];
    snprintf(
        body,
        sizeof(body),
        "{\"device_id\":\"%s\",\"role\":\"esp32\",\"display_name\":\"%s\",\"online\":true,"
        "\"telemetry\":{\"temperature\":%.1f,\"humidity\":%.1f,\"rssi\":%d,\"uptime_ms\":%lu}}",
        DEVICE_ID,
        DEVICE_ID,
        temp,
        humi,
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
        ESP_LOGI(TAG, "Telemetry uploaded: HTTP %d", status_code);
        return true;
    }

    ESP_LOGW(TAG, "Telemetry upload failed: err=%s HTTP=%d", esp_err_to_name(err), status_code);
    return false;
}

static bool post_battery_telemetry(const battery_data_t *data)
{
    if (!data) {
        return false;
    }
    if ((xEventGroupGetBits(wifi_event_group) & WIFI_CONNECTED_BIT) == 0) {
        ESP_LOGW(TAG, "Skip battery telemetry: Wi-Fi not connected");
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
        BATTERY_DEVICE_ID,
        data->voltage_v,
        data->current_ma,
        data->used_mah,
        data->remaining_pct,
        data->internal_resistance_ohm,
        data->charging ? "true" : "false",
        get_wifi_rssi(),
        uptime_ms);

    esp_http_client_config_t config = {
        .url = PLATFORM_URL,
        .method = HTTP_METHOD_POST,
        .timeout_ms = HTTP_TIMEOUT_MS,
    };

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) {
        ESP_LOGE(TAG, "Battery HTTP client init failed");
        return false;
    }

    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "X-ASDUN-Device-Id", BATTERY_DEVICE_ID);
    if (strlen(BATTERY_DEVICE_TOKEN) > 0) {
        esp_http_client_set_header(client, "X-ASDUN-Device-Token", BATTERY_DEVICE_TOKEN);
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

static void battery_monitor_task(void *arg)
{
    (void)arg;

    esp_err_t ret = BatteryMonitor_Init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Battery monitor disabled: %s", esp_err_to_name(ret));
        vTaskDelete(NULL);
        return;
    }

    TickType_t last_wake = xTaskGetTickCount();
    int64_t last_upload_ms = 0;

    while (1) {
        battery_data_t battery = {0};
        ret = BatteryMonitor_Update(&battery);
        if (ret == ESP_OK) {
            int64_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
            if (now_ms - last_upload_ms >= BATTERY_POST_INTERVAL_MS) {
                last_upload_ms = now_ms;
                post_battery_telemetry(&battery);
            }
        } else {
            ESP_LOGW(TAG, "Battery update failed: %s", esp_err_to_name(ret));
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1000));
    }
}

void app_main(void)
{
    wifi_init_sta();
    uart_init_for_tjc();
    DHT11_Init();
    vTaskDelay(pdMS_TO_TICKS(2000));
    send_invalid_to_tjc_screen();
    xTaskCreate(battery_monitor_task, "battery_monitor_task", 8192, NULL, 5, NULL);
    ESP_LOGI(TAG, "ESP32 ready: telemetry and battery upload start automatically");

    while (1) {
        read_dht11_once();

        vTaskDelay(pdMS_TO_TICKS(READ_INTERVAL_MS));
    }
}
