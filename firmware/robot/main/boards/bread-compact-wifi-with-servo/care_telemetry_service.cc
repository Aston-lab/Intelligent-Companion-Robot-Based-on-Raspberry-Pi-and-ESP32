#include "care_telemetry_service.h"

#include <cstdio>
#include <cstring>

#include "config.h"
#include "dht11_sensor.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "freertos/task.h"

namespace {

constexpr char kTag[] = "CareTelemetry";
constexpr float kSmoothAlpha = 0.30f;

int GetWifiRssi() {
    wifi_ap_record_t access_point{};
    return esp_wifi_sta_get_ap_info(&access_point) == ESP_OK ? access_point.rssi : 0;
}

bool PostJson(const char* device_id, const char* token, const char* body) {
    esp_http_client_config_t config{};
    config.url = CARE_PLATFORM_TELEMETRY_URL;
    config.method = HTTP_METHOD_POST;
    config.timeout_ms = CARE_HTTP_TIMEOUT_MS;

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == nullptr) {
        ESP_LOGE(kTag, "HTTP client init failed for %s", device_id);
        return false;
    }

    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "X-ASDUN-Device-Id", device_id);
    if (token != nullptr && token[0] != '\0') {
        esp_http_client_set_header(client, "X-ASDUN-Device-Token", token);
    }
    esp_http_client_set_post_field(client, body, static_cast<int>(std::strlen(body)));

    const esp_err_t error = esp_http_client_perform(client);
    const int status = error == ESP_OK ? esp_http_client_get_status_code(client) : 0;
    esp_http_client_cleanup(client);

    if (error != ESP_OK || status < 200 || status >= 300) {
        ESP_LOGW(kTag, "%s upload failed: err=%s HTTP=%d",
                 device_id, esp_err_to_name(error), status);
        return false;
    }
    return true;
}

bool IsPlausibleEnvironment(const DHT11_Data_TypeDef& data) {
    return data.temperature >= 0.0f && data.temperature <= 50.0f &&
           data.humidity >= 20.0f && data.humidity <= 90.0f;
}

}  // namespace

CareTelemetryService& CareTelemetryService::GetInstance() {
    static CareTelemetryService instance;
    return instance;
}

void CareTelemetryService::Start() {
    bool expected = false;
    if (!started_.compare_exchange_strong(expected, true)) {
        return;
    }

    data_mutex_ = xSemaphoreCreateMutex();
    if (data_mutex_ == nullptr) {
        ESP_LOGE(kTag, "Unable to create sensor data mutex");
        started_.store(false);
        return;
    }

    TaskHandle_t sensor_task = nullptr;
    if (xTaskCreate(SensorTask, "care_sensors", 4096, this, 2, &sensor_task) != pdPASS) {
        ESP_LOGE(kTag, "Unable to create care sensor task");
        vSemaphoreDelete(data_mutex_);
        data_mutex_ = nullptr;
        started_.store(false);
        return;
    }

    if (xTaskCreate(UploadTask, "care_upload", 6144, this, 2, nullptr) != pdPASS) {
        ESP_LOGE(kTag, "Unable to create care upload task");
        vTaskDelete(sensor_task);
        vSemaphoreDelete(data_mutex_);
        data_mutex_ = nullptr;
        started_.store(false);
        return;
    }

    ESP_LOGI(kTag, "Merged DHT11 and INA226 services started");
}

void CareTelemetryService::SetNetworkConnected(bool connected) {
    network_connected_.store(connected);
    ESP_LOGI(kTag, "Platform upload network=%s", connected ? "ready" : "offline");
}

void CareTelemetryService::SensorTask(void* argument) {
    auto* service = static_cast<CareTelemetryService*>(argument);
    DHT11_Init();

    bool battery_ready = BatteryMonitor_Init() == ESP_OK;
    if (!battery_ready) {
        ESP_LOGW(kTag, "INA226 unavailable; retrying every 10 seconds");
    }

    TickType_t last_wake = xTaskGetTickCount();
    uint32_t elapsed_ms = CARE_DHT_READ_INTERVAL_MS;
    uint32_t battery_retry_ms = 0;
    DHT11_Data_TypeDef environment{};

    while (true) {
        if (!battery_ready) {
            battery_retry_ms += CARE_BATTERY_READ_INTERVAL_MS;
            if (battery_retry_ms >= 10000) {
                battery_retry_ms = 0;
                battery_ready = BatteryMonitor_Init() == ESP_OK;
                ESP_LOGI(kTag, "INA226 retry result=%s", battery_ready ? "ready" : "unavailable");
            }
        }

        if (battery_ready) {
            battery_data_t battery{};
            if (BatteryMonitor_Update(&battery) == ESP_OK &&
                xSemaphoreTake(service->data_mutex_, pdMS_TO_TICKS(100)) == pdTRUE) {
                service->battery_ = battery;
                service->has_battery_ = true;
                xSemaphoreGive(service->data_mutex_);
            }
        }

        if (elapsed_ms >= CARE_DHT_READ_INTERVAL_MS) {
            elapsed_ms = 0;
            if (DHT11_Read_TempAndHumidity(&environment) == SUCCESS &&
                IsPlausibleEnvironment(environment) &&
                xSemaphoreTake(service->data_mutex_, pdMS_TO_TICKS(100)) == pdTRUE) {
                if (service->has_environment_) {
                    service->temperature_ += kSmoothAlpha *
                        (environment.temperature - service->temperature_);
                    service->humidity_ += kSmoothAlpha *
                        (environment.humidity - service->humidity_);
                } else {
                    service->temperature_ = environment.temperature;
                    service->humidity_ = environment.humidity;
                    service->has_environment_ = true;
                }
                xSemaphoreGive(service->data_mutex_);
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CARE_BATTERY_READ_INTERVAL_MS));
        elapsed_ms += CARE_BATTERY_READ_INTERVAL_MS;
    }
}

void CareTelemetryService::UploadTask(void* argument) {
    auto* service = static_cast<CareTelemetryService*>(argument);
    TickType_t last_wake = xTaskGetTickCount();

    while (true) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CARE_UPLOAD_INTERVAL_MS));
        if (!service->network_connected_.load()) {
            continue;
        }

        bool has_environment = false;
        bool has_battery = false;
        float temperature = 0.0f;
        float humidity = 0.0f;
        battery_data_t battery{};

        if (xSemaphoreTake(service->data_mutex_, pdMS_TO_TICKS(200)) == pdTRUE) {
            has_environment = service->has_environment_;
            has_battery = service->has_battery_;
            temperature = service->temperature_;
            humidity = service->humidity_;
            battery = service->battery_;
            xSemaphoreGive(service->data_mutex_);
        }

        if (has_environment) {
            service->PostEnvironment(temperature, humidity);
        }
        if (has_battery) {
            service->PostBattery(battery);
        }
    }
}

bool CareTelemetryService::PostEnvironment(float temperature, float humidity) {
    const unsigned long uptime_ms =
        static_cast<unsigned long>(xTaskGetTickCount() * portTICK_PERIOD_MS);
    char body[384];
    std::snprintf(body, sizeof(body),
        "{\"device_id\":\"%s\",\"role\":\"esp32\",\"display_name\":\"%s\","
        "\"online\":true,\"telemetry\":{\"temperature\":%.1f,\"humidity\":%.1f,"
        "\"rssi\":%d,\"uptime_ms\":%lu}}",
        CARE_TELEMETRY_DEVICE_ID, CARE_TELEMETRY_DEVICE_ID,
        temperature, humidity, GetWifiRssi(), uptime_ms);
    return PostJson(CARE_TELEMETRY_DEVICE_ID, CARE_TELEMETRY_DEVICE_TOKEN, body);
}

bool CareTelemetryService::PostBattery(const battery_data_t& battery) {
    const unsigned long uptime_ms =
        static_cast<unsigned long>(xTaskGetTickCount() * portTICK_PERIOD_MS);
    char body[512];
    std::snprintf(body, sizeof(body),
        "{\"device_id\":\"%s\",\"role\":\"battery_monitor\","
        "\"display_name\":\"Battery Monitor\",\"online\":true,\"telemetry\":{"
        "\"battery_voltage\":%.2f,\"battery_current_ma\":%.1f,"
        "\"battery_used_mah\":%.1f,\"battery_remaining_pct\":%.1f,"
        "\"battery_internal_resistance_ohm\":%.3f,\"battery_charging\":%s,"
        "\"rssi\":%d,\"uptime_ms\":%lu}}",
        CARE_BATTERY_DEVICE_ID, battery.voltage_v, battery.current_ma,
        battery.used_mah, battery.remaining_pct, battery.internal_resistance_ohm,
        battery.charging ? "true" : "false", GetWifiRssi(), uptime_ms);
    return PostJson(CARE_BATTERY_DEVICE_ID, CARE_BATTERY_DEVICE_TOKEN, body);
}
