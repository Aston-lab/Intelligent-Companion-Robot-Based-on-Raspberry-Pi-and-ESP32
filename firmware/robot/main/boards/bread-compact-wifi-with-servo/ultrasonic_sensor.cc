#include "ultrasonic_sensor.h"
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>

#define TAG "ULTRASONIC"

// HC-SR04 参数常量
static constexpr uint32_t kTriggerPulseUs    = 10;    // Trig 高电平脉宽(μs)
static constexpr uint32_t kSoundPerCmUs      = 58;    // 声速换算: 脉冲宽度÷58=距离(cm)
static constexpr uint32_t kMinValidCm        = 2;     // 最小有效距离(cm)
static constexpr uint32_t kMaxValidCm        = 400;   // 最大有效距离(cm)
static constexpr uint32_t kEchoSettleTimeoutUs = 1000; // 等待 Echo 归零超时(μs)

UltrasonicSensor::UltrasonicSensor(gpio_num_t trig_pin, gpio_num_t echo_pin,
                                   uint32_t timeout_us, uint32_t measure_interval_ms)
    : trig_pin_(trig_pin)
    , echo_pin_(echo_pin)
    , timeout_us_(timeout_us)
    , measure_interval_ms_(measure_interval_ms)
    , is_initialized_(false)
    , task_handle_(nullptr) {}

UltrasonicSensor::~UltrasonicSensor() {
    if (task_handle_ != nullptr) {
        vTaskDelete(task_handle_);
        task_handle_ = nullptr;
    }
}

bool UltrasonicSensor::Initialize() {
    if (is_initialized_) return true;

    ESP_LOGI(TAG, "初始化 HC-SR04: Trig=GPIO%d, Echo=GPIO%d", trig_pin_, echo_pin_);

    // Trig: 输出
    gpio_config_t trig_cfg = {
        .pin_bit_mask = (1ULL << trig_pin_),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t ret = gpio_config(&trig_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Trig GPIO 配置失败: %s", esp_err_to_name(ret));
        return false;
    }

    // Echo: 输入
    gpio_config_t echo_cfg = {
        .pin_bit_mask = (1ULL << echo_pin_),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ret = gpio_config(&echo_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Echo GPIO 配置失败: %s", esp_err_to_name(ret));
        return false;
    }

    // Trig 初始低电平
    gpio_set_level(trig_pin_, 0);
    vTaskDelay(pdMS_TO_TICKS(10));

    // 创建后台测量任务（低优先级，不影响运动控制和音频）
    BaseType_t task_ret = xTaskCreate(
        MeasurementTask,
        "ultrasonic",
        2048,         // 栈大小(字)，约 8KB
        this,
        3,            // 优先级低于电机/机器人(5)，不影响运动控制
        &task_handle_
    );
    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "创建测量任务失败");
        return false;
    }

    is_initialized_ = true;
    ESP_LOGI(TAG, "超声波传感器初始化完成，测量间隔=%lums", measure_interval_ms_);
    return true;
}

uint32_t UltrasonicSensor::GetDistanceCm() const {
    return latest_distance_cm_.load(std::memory_order_relaxed);
}

void UltrasonicSensor::MeasurementTask(void* param) {
    auto* sensor = static_cast<UltrasonicSensor*>(param);
    sensor->MeasureLoop();
}

void UltrasonicSensor::MeasureLoop() {
    TickType_t last_wake = xTaskGetTickCount();

    while (true) {
        uint32_t distance = 0;

        // 仅在 Echo 为低（空闲）时发起新测量。
        // 若 Echo 为高说明前次测量尚未结束，跳过本次周期。
        if (gpio_get_level(echo_pin_) == 0) {
            distance = MeasureOnce();
        }

        latest_distance_cm_.store(distance, std::memory_order_relaxed);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(measure_interval_ms_));
    }
}

uint32_t UltrasonicSensor::MeasureOnce() {
    // === 1. 等待 Echo 归零（防止前次测量残留干扰） ===
    uint32_t wait_us = 0;
    while (gpio_get_level(echo_pin_) != 0) {
        esp_rom_delay_us(10);
        wait_us += 10;
        if (wait_us > kEchoSettleTimeoutUs) {
            return 0;
        }
    }

    // === 2. 发送 10μs 触发脉冲 ===
    gpio_set_level(trig_pin_, 1);
    esp_rom_delay_us(kTriggerPulseUs);
    gpio_set_level(trig_pin_, 0);

    // === 3. 等待 Echo 变高（模块已发出 8 个 40kHz 脉冲，正等待回波） ===
    wait_us = 0;
    while (gpio_get_level(echo_pin_) == 0) {
        esp_rom_delay_us(2);
        wait_us += 2;
        if (wait_us > timeout_us_) {
            return 0;  // 超时，无回波（前方无障碍或超出量程）
        }
    }

    // === 4. 测量 Echo 高电平宽度 ===
    int64_t start_time = esp_timer_get_time();
    while (gpio_get_level(echo_pin_) != 0) {
        esp_rom_delay_us(2);
        wait_us += 2;
        if (wait_us > timeout_us_) {
            return 0;  // 回波超时
        }
    }
    int64_t pulse_width = esp_timer_get_time() - start_time;

    if (pulse_width <= 0) return 0;

    // === 5. 换算为距离: 脉宽(μs) ÷ 58 = 距离(cm) ===
    // 声速 340m/s → 0.034cm/μs → 往返 2 倍距离 → 1cm = 58μs 脉宽
    uint32_t distance_cm = static_cast<uint32_t>(pulse_width / kSoundPerCmUs);

    if (distance_cm < kMinValidCm || distance_cm > kMaxValidCm) {
        return 0;
    }

    return distance_cm;
}
