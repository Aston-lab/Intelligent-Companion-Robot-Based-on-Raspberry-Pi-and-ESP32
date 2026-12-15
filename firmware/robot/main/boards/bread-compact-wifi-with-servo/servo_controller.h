#ifndef __SERVO_CONTROLLER_H__
#define __SERVO_CONTROLLER_H__

#include <driver/ledc.h>
#include <driver/gpio.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <functional>
#include "config.h"
#include "mcp_server.h"

class ServoController {
public:
    struct Config {
        gpio_num_t gpio = GPIO_NUM_NC;
        ledc_channel_t ledc_channel = LEDC_CHANNEL_0;
        ledc_timer_t ledc_timer = LEDC_TIMER_0;
        const char* name = "servo";
        int min_angle = SERVO_MIN_DEGREE;
        int max_angle = SERVO_MAX_DEGREE;
        int center_angle = SERVO_DEFAULT_ANGLE;
        bool reverse = false;
        int min_pulsewidth_us = SERVO_MIN_PULSEWIDTH_US;
        int max_pulsewidth_us = SERVO_MAX_PULSEWIDTH_US;
        int max_speed_degree_per_sec = SERVO_MAX_SPEED_DEGREE_PER_SEC;
    };

    explicit ServoController(const Config& config);
    ServoController(gpio_num_t servo_pin,
                    ledc_channel_t ledc_channel = LEDC_CHANNEL_0,
                    ledc_timer_t ledc_timer = LEDC_TIMER_0,
                    const char* servo_name = "servo");
    ~ServoController();

    // 基本控制方法
    bool Initialize();
    void InitializeTools(const char* tool_prefix = "self.servo");  // 初始化MCP工具
    void SetAngle(int angle);
    int GetCurrentAngle() const { return current_angle_; }
    
    // 运动控制方法
    void SweepBetween(int min_angle, int max_angle, int speed_ms = 1000);
    void Stop();
    void Reset(); // 回到中心位置（90度）
    
    // 状态查询
    bool IsMoving() const { return is_moving_; }
    bool IsSweeping() const { return is_sweeping_; }
    
    // 设置回调函数（当运动完成时调用）
    void SetOnMoveCompleteCallback(std::function<void()> callback) {
        on_move_complete_callback_ = callback;
    }

private:
    // 硬件相关
    gpio_num_t servo_pin_;
    ledc_channel_t ledc_channel_;
    ledc_timer_t ledc_timer_;
    const char* servo_name_;
    int min_angle_;
    int max_angle_;
    int center_angle_;
    bool reverse_;
    int min_pulsewidth_us_;
    int max_pulsewidth_us_;
    int max_speed_degree_per_sec_;
    
    // 状态变量
    int current_angle_;
    int target_angle_;
    bool is_moving_;
    bool is_sweeping_;
    bool stop_requested_;
    
    // 任务和队列
    TaskHandle_t servo_task_handle_;
    QueueHandle_t command_queue_;
    
    // 回调函数
    std::function<void()> on_move_complete_callback_;
    
    // 命令类型
    enum CommandType {
        CMD_SET_ANGLE,
        CMD_SWEEP,
        CMD_STOP,
        CMD_RESET
    };
    
    // 命令结构
    struct ServoCommand {
        CommandType type;
        int param1;  // 角度或度数
        int param2;  // 最大角度（用于扫描）或速度
        int param3;  // 速度参数
    };
    
    // 私有方法
    void WriteAngle(int angle);
    uint32_t AngleToCompare(int angle);
    bool IsValidAngle(int angle) const;
    int ConstrainAngle(int angle) const;
    void NormalizeConfig();
    
    // 任务函数
    static void ServoTask(void* parameter);
    void ProcessCommands();
    void ExecuteSetAngle(int angle);
    void ExecuteSweep(int min_angle, int max_angle, int speed_ms);
    void SmoothMoveTo(int target_angle, int speed_ms = 500);
};

#endif // __SERVO_CONTROLLER_H__
