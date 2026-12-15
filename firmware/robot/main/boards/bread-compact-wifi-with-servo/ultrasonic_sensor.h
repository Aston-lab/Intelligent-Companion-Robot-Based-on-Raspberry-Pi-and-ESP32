#ifndef _ULTRASONIC_SENSOR_H_
#define _ULTRASONIC_SENSOR_H_

#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <atomic>

/**
 * HC-SR04 超声波测距传感器驱动。
 *
 * 设计为独立 FreeRTOS 任务后台测量，不阻塞调用者：
 * - Initialize() 创建测量任务，定时触发 HC-SR04 并记录距离。
 * - GetDistanceCm() 直接读取最新结果，零阻塞。
 * - 失效/超时返回 0。
 */
class UltrasonicSensor {
public:
    /**
     * @param trig_pin             Trig 触发引脚
     * @param echo_pin             Echo 回波引脚（⚠️ 需加 5V→3.3V 电阻分压！）
     * @param timeout_us           单次测量超时(μs)，约 5m 对应 30ms
     * @param measure_interval_ms  两次测量间隔(ms)
     */
    UltrasonicSensor(gpio_num_t trig_pin, gpio_num_t echo_pin,
                     uint32_t timeout_us = 30000,
                     uint32_t measure_interval_ms = 50);
    ~UltrasonicSensor();

    bool Initialize();

    /** 非阻塞读取最新距离(cm)，0 表示无效/超时 */
    uint32_t GetDistanceCm() const;

private:
    gpio_num_t trig_pin_;
    gpio_num_t echo_pin_;
    uint32_t timeout_us_;
    uint32_t measure_interval_ms_;

    std::atomic<uint32_t> latest_distance_cm_{0};
    bool is_initialized_;
    TaskHandle_t task_handle_;

    static void MeasurementTask(void* param);
    void MeasureLoop();
    uint32_t MeasureOnce();
};

#endif // _ULTRASONIC_SENSOR_H_
