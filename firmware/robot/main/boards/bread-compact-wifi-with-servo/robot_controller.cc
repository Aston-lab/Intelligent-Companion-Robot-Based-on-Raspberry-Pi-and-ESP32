#include "robot_controller.h"
#include "ultrasonic_sensor.h"
#include <esp_log.h>

#define TAG "RobotCtrl"

static constexpr uint32_t kCommandQueueLength = 4;

RobotController::RobotController(const Config& config)
    : motor_(config.motor)
    , head_(config.head)
    , left_arm_(config.left_arm)
    , right_arm_(config.right_arm)
    , ultrasonic_(config.ultrasonic)
    , is_initialized_(false)
    , is_moving_(false)
    , task_handle_(nullptr)
    , command_queue_(nullptr) {}

RobotController::~RobotController() {
    StopAll();
    if (task_handle_ != nullptr) {
        vTaskDelete(task_handle_);
        task_handle_ = nullptr;
    }
    if (command_queue_ != nullptr) {
        vQueueDelete(command_queue_);
        command_queue_ = nullptr;
    }
}

bool RobotController::Initialize() {
    if (is_initialized_) return true;

    if (motor_ == nullptr) {
        ESP_LOGE(TAG, "电机未配置，无法初始化");
        return false;
    }
    if (left_arm_ == nullptr || right_arm_ == nullptr) {
        ESP_LOGW(TAG, "手臂舵机未配置，组合动作将不可用");
    }

    command_queue_ = xQueueCreate(kCommandQueueLength, sizeof(RobotCommand));
    if (command_queue_ == nullptr) {
        ESP_LOGE(TAG, "创建命令队列失败");
        return false;
    }

    BaseType_t ret = xTaskCreate(
        RobotTask,
        "robot_ctrl",
        4096,
        this,
        5,
        &task_handle_
    );
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "创建机器人任务失败");
        vQueueDelete(command_queue_);
        command_queue_ = nullptr;
        return false;
    }

    is_initialized_ = true;
    ESP_LOGI(TAG, "机器人控制器初始化完成");
    return true;
}

void RobotController::InitializeTools() {
    auto& mcp_server = McpServer::GetInstance();

    mcp_server.AddTool("self.robot.move",
                       "控制机器人整体移动，行走时双臂协调摆动。"
                       "direction: 方向，可选 forward(前进), backward(后退), turn_left(左转), turn_right(右转)，默认forward。"
                       "speed: 速度(0-1000)，默认150为慢速行走。"
                       "duration: 持续时间(毫秒)，范围500-10000，默认8000ms。",
                       PropertyList({
                           Property("direction", kPropertyTypeString, "forward"),
                           Property("speed", kPropertyTypeInteger, ROBOT_DEFAULT_MOVE_SPEED, 0, 1000),
                           Property("duration", kPropertyTypeInteger, ROBOT_DEFAULT_MOVE_DURATION_MS, 500, 10000)
                       }),
                       [this](const PropertyList& properties) -> ReturnValue {
                           std::string direction = properties["direction"].value<std::string>();
                           int speed = properties["speed"].value<int>();
                           int duration = properties["duration"].value<int>();

                           MotorController::Action motor_action;
                           if (direction == "forward") {
                               motor_action = MotorController::Action::kForward;
                           } else if (direction == "backward") {
                               motor_action = MotorController::Action::kBackward;
                           } else if (direction == "turn_left") {
                               motor_action = MotorController::Action::kTurnLeft;
                           } else if (direction == "turn_right") {
                               motor_action = MotorController::Action::kTurnRight;
                           } else {
                               return "无效的方向，可选: forward, backward, turn_left, turn_right";
                           }

                           if (!Move(motor_action, speed, duration)) {
                               return "机器人控制器未就绪";
                           }
                           return "机器人开始" + direction + " " + std::to_string(duration) + "ms";
                       });

    mcp_server.AddTool("self.robot.start_patrol",
                       "开始避障巡逻模式：机器人持续前进，遇到障碍物后停下一分为二左右探测，"
                       "选择较宽敞的方向转向后继续前进。达到最大避障次数后巡逻结束。"
                       "前进时头部左右扫描观察周围，双臂交替摆动。"
                       "巡逻过程中可用 self.robot.stop_all 急停。"
                       "需要超声波传感器才能正常工作。",
                       PropertyList(),
                       [this](const PropertyList&) -> ReturnValue {
                           if (!StartPatrol()) {
                               return "机器人控制器未就绪";
                           }
                           return "开始折返巡逻模式";
                       });

    mcp_server.AddTool("self.robot.stop_all",
                       "立即停止所有电机和舵机动作，急停。",
                       PropertyList(),
                       [this](const PropertyList&) -> ReturnValue {
                           StopAll();
                           return "所有动作已停止";
                       });

    mcp_server.AddTool("self.robot.get_status",
                       "获取机器人当前动作状态，返回是否动作中。",
                       PropertyList(),
                       [this](const PropertyList&) -> ReturnValue {
                           return GetStatusJson();
                       });

    ESP_LOGI(TAG, "机器人 MCP 工具注册完成");
}

bool RobotController::Move(MotorController::Action action, uint32_t speed, uint32_t duration_ms) {
    if (!is_initialized_ || command_queue_ == nullptr) {
        ESP_LOGW(TAG, "机器人控制器未初始化");
        return false;
    }

    if (duration_ms < 500) duration_ms = 500;
    if (duration_ms > 10000) duration_ms = 10000;
    if (speed > 1000) speed = 1000;

    // 新动作覆盖等待中的旧动作
    xQueueReset(command_queue_);
    RobotCommand cmd = {CMD_MOVE, action, speed, duration_ms};
    return xQueueSend(command_queue_, &cmd, pdMS_TO_TICKS(20)) == pdTRUE;
}

bool RobotController::StartPatrol() {
    if (!is_initialized_ || command_queue_ == nullptr) {
        ESP_LOGW(TAG, "机器人控制器未初始化");
        return false;
    }
    xQueueReset(command_queue_);
    RobotCommand cmd = {CMD_PATROL, MotorController::Action::kForward, 0, 0};
    return xQueueSend(command_queue_, &cmd, pdMS_TO_TICKS(20)) == pdTRUE;
}

void RobotController::StopAll() {
    // 直接停止电机（即使没有任务队列也能用）
    if (motor_ != nullptr) motor_->Stop();

    // 通过队列发送急停命令（任务在处理动作时会周期性检查队列）
    if (command_queue_ != nullptr) {
        xQueueReset(command_queue_);
        RobotCommand cmd = {CMD_STOP_ALL, MotorController::Action::kStop, 0, 0};
        xQueueSend(command_queue_, &cmd, 0);
    }

    // 手臂回中
    if (left_arm_ != nullptr) left_arm_->SetAngle(90);
    if (right_arm_ != nullptr) right_arm_->SetAngle(90);

    // 头部回中（巡逻模式中正在扫描时使用）
    if (head_ != nullptr) {
        head_->Stop();
        vTaskDelay(pdMS_TO_TICKS(200));
        head_->SetAngle(90);
    }

    is_moving_ = false;
}

std::string RobotController::GetStatusJson() const {
    return std::string("{\"moving\":") + (is_moving_ ? "true" : "false") + "}";
}

// ---- FreeRTOS 任务 ----

void RobotController::RobotTask(void* parameter) {
    auto* controller = static_cast<RobotController*>(parameter);
    controller->ProcessCommands();
}

void RobotController::ProcessCommands() {
    RobotCommand cmd;
    while (true) {
        if (xQueueReceive(command_queue_, &cmd, portMAX_DELAY) == pdTRUE) {
            switch (cmd.type) {
                case CMD_MOVE:
                    ExecuteMove(cmd.action, cmd.speed, cmd.duration_ms);
                    break;
                case CMD_PATROL:
                    ExecutePatrol();
                    break;
                case CMD_STOP_ALL:
                    ExecuteStopAll();
                    break;
            }
        }
    }
}

// ---- 动作执行 ----

void RobotController::ExecuteMove(MotorController::Action action, uint32_t speed, uint32_t duration_ms) {
    const char* action_str = "";
    if (action == MotorController::Action::kForward) action_str = "forward";
    else if (action == MotorController::Action::kBackward) action_str = "backward";
    else if (action == MotorController::Action::kTurnLeft) action_str = "turn_left";
    else if (action == MotorController::Action::kTurnRight) action_str = "turn_right";

    ESP_LOGI(TAG, "执行动作: %s, speed=%lu, duration=%lums", action_str, speed, duration_ms);
    is_moving_ = true;

    // 后退：不摆臂，仅电机 + 等待循环
    if (action == MotorController::Action::kBackward) {
        motor_->Move(action, speed, duration_ms);
        uint32_t elapsed = 0;
        while (elapsed < duration_ms) {
            uint32_t wait = 200;
            if (wait > duration_ms - elapsed) wait = duration_ms - elapsed;

            RobotCommand cmd;
            if (xQueueReceive(command_queue_, &cmd, pdMS_TO_TICKS(wait)) == pdTRUE) {
                if (cmd.type == CMD_STOP_ALL) {
                    motor_->Stop();
                    break;
                }
                elapsed += wait;
                continue;
            }
            elapsed += wait;
        }
        is_moving_ = false;
        ESP_LOGI(TAG, "后退完成");
        return;
    }

    // 前进/左转/右转：电机 + 交替摆臂
    if (left_arm_ == nullptr || right_arm_ == nullptr) {
        ESP_LOGW(TAG, "手臂舵机未就绪，仅执行电机动作");
        motor_->Move(action, speed, duration_ms);
        vTaskDelay(pdMS_TO_TICKS(duration_ms));
        is_moving_ = false;
        return;
    }

    // 预置手臂到初始摆动位置，再启动电机
    // 左右舵机镜像安装，相同角度=相反物理方向，因此都用 90+swing
    left_arm_->SetAngle(90 + ROBOT_ARM_SWING_ANGLE);
    right_arm_->SetAngle(90 + ROBOT_ARM_SWING_ANGLE);
    motor_->Move(action, speed, duration_ms);

    bool phase = false;
    uint32_t elapsed = 0;

    while (elapsed < duration_ms) {
        uint32_t wait = ROBOT_ARM_SWING_INTERVAL_MS;
        if (wait > duration_ms - elapsed) {
            wait = duration_ms - elapsed;
        }

        RobotCommand cmd;
        if (xQueueReceive(command_queue_, &cmd, pdMS_TO_TICKS(wait)) == pdTRUE) {
            if (cmd.type == CMD_STOP_ALL) {
                motor_->Stop();
                break;
            }
            // 防御：跳过本次摆动但继续计时
            elapsed += wait;
            continue;
        }

        int swing = phase ? ROBOT_ARM_SWING_ANGLE : -ROBOT_ARM_SWING_ANGLE;
        left_arm_->SetAngle(90 + swing);
        right_arm_->SetAngle(90 + swing);
        phase = !phase;

        elapsed += wait;
    }

    // 手臂平滑回中
    left_arm_->SetAngle(90);
    right_arm_->SetAngle(90);

    is_moving_ = false;
    ESP_LOGI(TAG, "动作完成: %s", action_str);
}

void RobotController::ExecutePatrol() {
    if (ultrasonic_ == nullptr) {
        ESP_LOGE(TAG, "超声波传感器未配置，巡逻模式不可用");
        is_moving_ = false;
        return;
    }

    ESP_LOGI(TAG, "开始避障巡逻模式，最大 %d 次避障", ROBOT_PATROL_CYCLES);
    is_moving_ = true;

    int obstacle_count = 0;
    const uint32_t kCheckIntervalMs = 50;

    while (obstacle_count < ROBOT_PATROL_CYCLES) {
        ESP_LOGI(TAG, "巡逻前进中 (已避障 %d/%d 次)", obstacle_count, ROBOT_PATROL_CYCLES);

        // === 前进段：持续前进 + 交替摆臂 + 头部扫视 + 超声波监测 ===
        if (head_ != nullptr) {
            head_->SweepBetween(ROBOT_PATROL_HEAD_MIN, ROBOT_PATROL_HEAD_MAX, ROBOT_PATROL_HEAD_SPEED);
        }
        // 持续前进（duration=0 表示一直跑到遇到障碍物为止）
        motor_->Move(MotorController::Action::kForward, ROBOT_PATROL_FORWARD_SPEED, 0);

        // 预置手臂到初始摆动位置
        if (left_arm_ != nullptr) left_arm_->SetAngle(90 + ROBOT_ARM_SWING_ANGLE);
        if (right_arm_ != nullptr) right_arm_->SetAngle(90 + ROBOT_ARM_SWING_ANGLE);

        // 前进循环：超声波避障监测 + 交替摆臂 + 急停检查
        uint32_t consecutive_obstacle = 0;
        uint32_t last_swing_ms = 0;
        uint32_t elapsed = 0;
        bool phase = false;

        while (true) {  // 持续前进，直到障碍物或急停
            // 【超声波避障】非阻塞读取最新距离
            uint32_t dist = ultrasonic_->GetDistanceCm();
            if (dist > 0 && dist < ULTRASONIC_OBSTACLE_THRESHOLD_CM) {
                consecutive_obstacle++;
                if (consecutive_obstacle >= ROBOT_PATROL_OBSTACLE_CONSECUTIVE) {
                    ESP_LOGI(TAG, "避障触发: 连续%d次障碍物(距离=%lucm), 停止前进",
                             ROBOT_PATROL_OBSTACLE_CONSECUTIVE, dist);
                    motor_->Stop();
                    break;  // 退出前进，进入避障处理
                }
            } else {
                consecutive_obstacle = 0;  // 无障碍或读数无效时重置计数
            }

            // 急停检查
            RobotCommand cmd;
            if (xQueueReceive(command_queue_, &cmd, pdMS_TO_TICKS(kCheckIntervalMs)) == pdTRUE) {
                if (cmd.type == CMD_STOP_ALL) {
                    motor_->Stop();
                    goto patrol_cleanup;
                }
                elapsed += kCheckIntervalMs;
                continue;
            }

            // 交替摆臂（按间隔执行）
            if (elapsed - last_swing_ms >= ROBOT_ARM_SWING_INTERVAL_MS) {
                int swing = phase ? ROBOT_ARM_SWING_ANGLE : -ROBOT_ARM_SWING_ANGLE;
                if (left_arm_ != nullptr) left_arm_->SetAngle(90 + swing);
                if (right_arm_ != nullptr) right_arm_->SetAngle(90 + swing);
                phase = !phase;
                last_swing_ms = elapsed;
            }

            elapsed += kCheckIntervalMs;
        }

        // === 避障处理：停车 → 左右探测 → 选方向 ===

        // 停止头部扫视，手臂回中
        if (head_ != nullptr) {
            head_->Stop();
            vTaskDelay(pdMS_TO_TICKS(200));
            head_->SetAngle(90);
        }
        if (left_arm_ != nullptr) left_arm_->SetAngle(90);
        if (right_arm_ != nullptr) right_arm_->SetAngle(90);
        vTaskDelay(pdMS_TO_TICKS(200));

        obstacle_count++;

        // 【左转测左】超声波固定在底盘上，靠车身旋转指向不同方向
        motor_->Move(MotorController::Action::kTurnLeft, ROBOT_PATROL_OBSTACLE_TURN_SPEED, ROBOT_PATROL_OBSTACLE_TURN_MS);
        vTaskDelay(pdMS_TO_TICKS(ROBOT_PATROL_OBSTACLE_TURN_MS + ROBOT_PATROL_OBSTACLE_SETTLE_MS));
        uint32_t dist_left = ultrasonic_->GetDistanceCm();
        ESP_LOGI(TAG, "避障: 左侧距离=%lu cm", dist_left);

        // 【右转测右】先回中再继续右转到右侧
        motor_->Move(MotorController::Action::kTurnRight, ROBOT_PATROL_OBSTACLE_TURN_SPEED, ROBOT_PATROL_OBSTACLE_TURN_MS * 1.7);   //修正
        vTaskDelay(pdMS_TO_TICKS(ROBOT_PATROL_OBSTACLE_TURN_MS * 2 + ROBOT_PATROL_OBSTACLE_SETTLE_MS));
        uint32_t dist_right = ultrasonic_->GetDistanceCm();
        ESP_LOGI(TAG, "避障: 右侧距离=%lu cm", dist_right);

        // 【选方向】比较两侧，转回宽敞方向
        if (dist_left >= dist_right && dist_left > 0) {
            ESP_LOGI(TAG, "避障: 选择左侧(左=%lu, 右=%lu)", dist_left, dist_right);
            // 当前面向右侧（花了 2×TURN_MS 从左侧转过来的），
            // 要回到左侧方向也需要同样时长
            motor_->Move(MotorController::Action::kTurnLeft, ROBOT_PATROL_OBSTACLE_TURN_SPEED, ROBOT_PATROL_OBSTACLE_TURN_MS * 2.3);    //修正，希望转回时间多一点
            vTaskDelay(pdMS_TO_TICKS(ROBOT_PATROL_OBSTACLE_TURN_MS + 100));
        } else {
            ESP_LOGI(TAG, "避障: 选择右侧(左=%lu, 右=%lu)", dist_left, dist_right);
            // 已面向右侧，直接前进
        }

        vTaskDelay(pdMS_TO_TICKS(200));  // 停顿后进入下一轮
    }

patrol_cleanup:
    if (left_arm_ != nullptr) left_arm_->SetAngle(90);
    if (right_arm_ != nullptr) right_arm_->SetAngle(90);
    if (head_ != nullptr) {
        head_->Stop();
        vTaskDelay(pdMS_TO_TICKS(200));
        head_->SetAngle(90);
    }
    is_moving_ = false;
    ESP_LOGI(TAG, "巡逻模式结束 (共避障 %d 次)", obstacle_count);
}

void RobotController::ExecuteStopAll() {
    ESP_LOGI(TAG, "急停所有动作");
    if (motor_ != nullptr) motor_->Stop();
    if (left_arm_ != nullptr) left_arm_->SetAngle(90);
    if (right_arm_ != nullptr) right_arm_->SetAngle(90);
    if (head_ != nullptr) {
        head_->Stop();
        vTaskDelay(pdMS_TO_TICKS(200));
        head_->SetAngle(90);
    }
    is_moving_ = false;
}
