#ifndef __ROBOT_CONTROLLER_H__
#define __ROBOT_CONTROLLER_H__

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <string>

#include "motor_controller.h"
#include "servo_controller.h"
#include "mcp_server.h"

class UltrasonicSensor;  // 前置声明，头文件不依赖 ultrasonic_sensor.h

class RobotController {
public:
    struct Config {
        MotorController* motor = nullptr;
        ServoController* head = nullptr;
        ServoController* left_arm = nullptr;
        ServoController* right_arm = nullptr;
        UltrasonicSensor* ultrasonic = nullptr;  // 可选，为 nullptr 时 patrol 降级为纯前进+摆臂
    };

    explicit RobotController(const Config& config);
    ~RobotController();

    bool Initialize();
    void InitializeTools();

    // Public actions (thread-safe, 通过命令队列异步执行)
    bool Move(MotorController::Action action, uint32_t speed, uint32_t duration_ms);
    bool StartPatrol();
    void StopAll();

    std::string GetStatusJson() const;

private:
    enum CommandType {
        CMD_MOVE,
        CMD_STOP_ALL,
        CMD_PATROL,
    };

    struct RobotCommand {
        CommandType type;
        MotorController::Action action;
        uint32_t speed;
        uint32_t duration_ms;
    };

    // 子控制器（不拥有，仅引用）
    MotorController* motor_;
    ServoController* head_;
    ServoController* left_arm_;
    ServoController* right_arm_;
    UltrasonicSensor* ultrasonic_;

    // 状态
    bool is_initialized_;
    bool is_moving_;

    // FreeRTOS 任务和队列
    TaskHandle_t task_handle_;
    QueueHandle_t command_queue_;

    static void RobotTask(void* parameter);
    void ProcessCommands();

    // 动作执行（在任务上下文中调用）
    void ExecuteMove(MotorController::Action action, uint32_t speed, uint32_t duration_ms);
    void ExecutePatrol();
    void ExecuteStopAll();
};

#endif // __ROBOT_CONTROLLER_H__
