#pragma once

#include <atomic>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "ina226_battery.h"

class CareTelemetryService {
public:
    static CareTelemetryService& GetInstance();

    void Start();
    void SetNetworkConnected(bool connected);

private:
    CareTelemetryService() = default;
    CareTelemetryService(const CareTelemetryService&) = delete;
    CareTelemetryService& operator=(const CareTelemetryService&) = delete;

    static void SensorTask(void* argument);
    static void UploadTask(void* argument);

    bool PostEnvironment(float temperature, float humidity);
    bool PostBattery(const battery_data_t& battery);

    std::atomic<bool> started_{false};
    std::atomic<bool> network_connected_{false};
    SemaphoreHandle_t data_mutex_ = nullptr;

    bool has_environment_ = false;
    bool has_battery_ = false;
    float temperature_ = 0.0f;
    float humidity_ = 0.0f;
    battery_data_t battery_{};
};
