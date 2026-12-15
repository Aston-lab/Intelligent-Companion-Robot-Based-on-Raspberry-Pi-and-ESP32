#ifndef __MOTOR_CONTROLLER_H__
#define __MOTOR_CONTROLLER_H__

#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_log.h>
#include "config.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

class MotorController {
public:
    MotorController();
    ~MotorController();

    bool Initialize();

    // 基本动作
    void Forward(uint32_t speed = 300);
    void Backward(uint32_t speed = 300);
    void TurnLeft(uint32_t speed = 300);
    void TurnRight(uint32_t speed = 300);
    void Stop();

    //mcp
    void InitializeTools();

private:
    bool is_initialized_;

    // PWM通道
    ledc_channel_t channel_left_;
    ledc_channel_t channel_right_;

    // 初始化函数
    void InitGPIO();
    void InitPWM();

    void SetSpeed(uint32_t left, uint32_t right);
};

#endif