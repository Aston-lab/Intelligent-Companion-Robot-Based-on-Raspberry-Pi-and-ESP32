#ifndef __MOTOR_CONTROLLER_H__
#define __MOTOR_CONTROLLER_H__

#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <string>

#include "config.h"

class MotorController {
public:
    enum class Action {
        kStop,
        kForward,
        kBackward,
        kTurnLeft,
        kTurnRight
    };

    MotorController();
    ~MotorController();

    bool Initialize();

    // 下发一个带持续时间的电机动作。函数只把命令放进队列，不在调用线程里阻塞等待。
    bool Move(Action action, uint32_t speed = 300, uint32_t duration_ms = 1000);

    // 急停：立即把 PWM 清零，并通知电机任务停止当前动作。
    void Stop();

    bool IsMoving() const { return is_moving_; }
    Action CurrentAction() const { return current_action_; }
    std::string GetStatusJson() const;

    void InitializeTools();

private:
    struct MotorCommand {
        Action action;
        uint32_t speed;
        uint32_t duration_ms;
    };

    bool is_initialized_;
    bool is_moving_;
    Action current_action_;
    uint32_t current_speed_;

    ledc_channel_t channel_left_;
    ledc_channel_t channel_right_;

    TaskHandle_t motor_task_handle_;
    QueueHandle_t command_queue_;

    void InitGPIO();
    void InitPWM();

    static void MotorTask(void* parameter);
    void ProcessCommands();
    bool ExecuteCommand(const MotorCommand& command, MotorCommand* next_command);

    void ApplyAction(Action action, uint32_t speed);
    void ApplyForward(uint32_t speed);
    void ApplyBackward(uint32_t speed);
    void ApplyTurnLeft(uint32_t speed);
    void ApplyTurnRight(uint32_t speed);
    void ApplyStop();

    void SetSpeed(uint32_t left, uint32_t right);
    uint32_t ClampSpeed(uint32_t speed) const;
    uint32_t ClampDuration(Action action, uint32_t duration_ms) const;
    const char* ActionToString(Action action) const;
};

#endif
