#include "motor_controller.h"

#include "mcp_server.h"

static const char *TAG = "MOTOR_CTRL";
static constexpr uint32_t kMotorCommandQueueLength = 4;
static constexpr uint32_t kMotorCommandCheckIntervalMs = 50;
static constexpr uint32_t kMotorMaxSpeed = 1000;
static constexpr uint32_t kMotorMinDurationMs = 100;
static constexpr uint32_t kMotorMaxDurationMs = 10000;

MotorController::MotorController()
    : is_initialized_(false),
      is_moving_(false),
      current_action_(Action::kStop),
      current_speed_(0),
      channel_left_(LEDC_CHANNEL_1),
      channel_right_(LEDC_CHANNEL_2),
      motor_task_handle_(nullptr),
      command_queue_(nullptr) {}

MotorController::~MotorController() {
    Stop();
    if (motor_task_handle_ != nullptr) {
        vTaskDelete(motor_task_handle_);
        motor_task_handle_ = nullptr;
    }
    if (command_queue_ != nullptr) {
        vQueueDelete(command_queue_);
        command_queue_ = nullptr;
    }
}

bool MotorController::Initialize() {
    if (is_initialized_) return true;

    ESP_LOGI(TAG, "初始化电机控制器...");

    InitGPIO();
    InitPWM();

    Stop();

    command_queue_ = xQueueCreate(kMotorCommandQueueLength, sizeof(MotorCommand));
    if (command_queue_ == nullptr) {
        ESP_LOGE(TAG, "创建电机命令队列失败");
        return false;
    }

    BaseType_t task_ret = xTaskCreate(
        MotorTask,
        "motor_task",
        4096,
        this,
        5,
        &motor_task_handle_
    );
    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "创建电机任务失败");
        vQueueDelete(command_queue_);
        command_queue_ = nullptr;
        return false;
    }

    is_initialized_ = true;
    ApplyStop();

    ESP_LOGI(TAG, "电机初始化完成，默认不执行上电移动测试");
    return true;
}

void MotorController::InitGPIO() {
    gpio_config_t io_conf = {};
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask =
        (1ULL << MOTOR_AIN1) |
        (1ULL << MOTOR_AIN2) |
        (1ULL << MOTOR_BIN1) |
        (1ULL << MOTOR_BIN2);

    gpio_config(&io_conf);
}

void MotorController::InitPWM() {
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = MOTOR_PWM_RESOLUTION,
        .timer_num = LEDC_TIMER_1,
        .freq_hz = MOTOR_PWM_FREQ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    esp_err_t ret = ledc_timer_config(&timer);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "LEDC定时器配置失败: %s", esp_err_to_name(ret));
    }

    ledc_channel_config_t chA = {
        .gpio_num = MOTOR_PWMA,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = channel_right_,
        .timer_sel = LEDC_TIMER_1,
        .duty = 0
    };

    ret = ledc_channel_config(&chA);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "LEDC通道A(PWMA)配置失败: %s", esp_err_to_name(ret));
    }

    ledc_channel_config_t chB = {
        .gpio_num = MOTOR_PWMB,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = channel_left_,
        .timer_sel = LEDC_TIMER_1,
        .duty = 0
    };

    ret = ledc_channel_config(&chB);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "LEDC通道B(PWMB)配置失败: %s", esp_err_to_name(ret));
    }
}

void MotorController::SetSpeed(uint32_t left, uint32_t right) {
    left = ClampSpeed(left);
    right = ClampSpeed(right);

    ledc_set_duty(LEDC_LOW_SPEED_MODE, channel_left_, left);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, channel_left_);

    ledc_set_duty(LEDC_LOW_SPEED_MODE, channel_right_, right);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, channel_right_);
}

void MotorController::ApplyForward(uint32_t speed) {
    ESP_LOGI(TAG, "前进");

    // 左电机
    gpio_set_level(MOTOR_BIN1, 0);
    gpio_set_level(MOTOR_BIN2, 1);

    // 右电机
    gpio_set_level(MOTOR_AIN1, 0);
    gpio_set_level(MOTOR_AIN2, 1);

    SetSpeed(speed, speed);
}

void MotorController::ApplyBackward(uint32_t speed) {
    ESP_LOGI(TAG, "后退");

    gpio_set_level(MOTOR_BIN1, 1);
    gpio_set_level(MOTOR_BIN2, 0);

    gpio_set_level(MOTOR_AIN1, 1);
    gpio_set_level(MOTOR_AIN2, 0);

    SetSpeed(speed, speed);
}

void MotorController::ApplyTurnLeft(uint32_t speed) {
    ESP_LOGI(TAG, "原地左转");

    // 左轮后退，右轮前进，两侧同速 → 车身以中心为轴逆时针旋转
    gpio_set_level(MOTOR_BIN1, 1);
    gpio_set_level(MOTOR_BIN2, 0);

    gpio_set_level(MOTOR_AIN1, 0);
    gpio_set_level(MOTOR_AIN2, 1);

    SetSpeed(speed, speed);
}

void MotorController::ApplyTurnRight(uint32_t speed) {
    ESP_LOGI(TAG, "原地右转");

    // 左轮前进，右轮后退，两侧同速 → 车身以中心为轴顺时针旋转
    gpio_set_level(MOTOR_BIN1, 0);
    gpio_set_level(MOTOR_BIN2, 1);

    gpio_set_level(MOTOR_AIN1, 1);
    gpio_set_level(MOTOR_AIN2, 0);

    SetSpeed(speed, speed);
}

void MotorController::ApplyStop() {
    ESP_LOGI(TAG, "停止");

    SetSpeed(0, 0);
    current_action_ = Action::kStop;
    current_speed_ = 0;
    is_moving_ = false;
}

void MotorController::ApplyAction(Action action, uint32_t speed) {
    speed = ClampSpeed(speed);

    switch (action) {
        case Action::kForward:
            ApplyForward(speed);
            break;
        case Action::kBackward:
            ApplyBackward(speed);
            break;
        case Action::kTurnLeft:
            ApplyTurnLeft(speed);
            break;
        case Action::kTurnRight:
            ApplyTurnRight(speed);
            break;
        case Action::kStop:
        default:
            ApplyStop();
            return;
    }

    current_action_ = action;
    current_speed_ = speed;
    is_moving_ = true;
}

bool MotorController::Move(Action action, uint32_t speed, uint32_t duration_ms) {
    if (!is_initialized_ || command_queue_ == nullptr) {
        ESP_LOGW(TAG, "电机尚未初始化，忽略动作命令");
        return false;
    }

    MotorCommand command = {
        .action = action,
        .speed = ClampSpeed(speed),
        .duration_ms = ClampDuration(action, duration_ms),
    };

    // 新动作覆盖等待中的旧动作。正在执行的动作会在最多 50ms 内收到新命令。
    xQueueReset(command_queue_);
    return xQueueSend(command_queue_, &command, pdMS_TO_TICKS(20)) == pdTRUE;
}

void MotorController::Stop() {
    if (command_queue_ != nullptr) {
        MotorCommand command = {
            .action = Action::kStop,
            .speed = 0,
            .duration_ms = 0,
        };
        xQueueReset(command_queue_);
        xQueueSend(command_queue_, &command, 0);
    }

    if (is_initialized_) {
        ApplyStop();
    }
}

void MotorController::MotorTask(void* parameter) {
    auto* controller = static_cast<MotorController*>(parameter);
    controller->ProcessCommands();
}

void MotorController::ProcessCommands() {
    MotorCommand command;

    while (true) {
        if (xQueueReceive(command_queue_, &command, portMAX_DELAY) == pdTRUE) {
            MotorCommand next_command;
            bool has_next_command = false;
            do {
                has_next_command = ExecuteCommand(command, &next_command);
                if (has_next_command) {
                    command = next_command;
                }
            } while (has_next_command);
        }
    }
}

bool MotorController::ExecuteCommand(const MotorCommand& command, MotorCommand* next_command) {
    if (command.action == Action::kStop) {
        ApplyStop();
        return false;
    }

    ApplyAction(command.action, command.speed);

    // duration_ms == 0: 持续运行模式，直到收到停止命令（巡逻避障使用）
    if (command.duration_ms == 0) {
        while (true) {
            MotorCommand incoming;
            if (xQueueReceive(command_queue_, &incoming, pdMS_TO_TICKS(kMotorCommandCheckIntervalMs)) == pdTRUE) {
                if (incoming.action == Action::kStop) {
                    ApplyStop();
                    return false;
                }
                *next_command = incoming;
                return true;
            }
        }
    }

    uint32_t elapsed_ms = 0;
    while (elapsed_ms < command.duration_ms) {
        uint32_t wait_ms = command.duration_ms - elapsed_ms;
        if (wait_ms > kMotorCommandCheckIntervalMs) {
            wait_ms = kMotorCommandCheckIntervalMs;
        }

        MotorCommand incoming;
        if (xQueueReceive(command_queue_, &incoming, pdMS_TO_TICKS(wait_ms)) == pdTRUE) {
            if (incoming.action == Action::kStop) {
                ApplyStop();
                return false;
            }

            *next_command = incoming;
            return true;
        }

        elapsed_ms += wait_ms;
    }

    ApplyStop();
    return false;
}

uint32_t MotorController::ClampSpeed(uint32_t speed) const {
    if (speed > kMotorMaxSpeed) {
        return kMotorMaxSpeed;
    }
    return speed;
}

uint32_t MotorController::ClampDuration(Action action, uint32_t duration_ms) const {
    if (action == Action::kStop) {
        return 0;
    }
    // duration_ms == 0 表示持续运行，直到收到 Stop 命令（巡逻避障模式使用）
    if (duration_ms == 0) {
        return 0;
    }
    if (duration_ms < kMotorMinDurationMs) {
        return kMotorMinDurationMs;
    }
    if (duration_ms > kMotorMaxDurationMs) {
        return kMotorMaxDurationMs;
    }
    return duration_ms;
}

const char* MotorController::ActionToString(Action action) const {
    switch (action) {
        case Action::kForward:
            return "forward";
        case Action::kBackward:
            return "backward";
        case Action::kTurnLeft:
            return "turn_left";
        case Action::kTurnRight:
            return "turn_right";
        case Action::kStop:
        default:
            return "stop";
    }
}

std::string MotorController::GetStatusJson() const {
    return std::string("{\"action\":\"") + ActionToString(current_action_) +
        "\",\"moving\":" + (is_moving_ ? "true" : "false") +
        ",\"speed\":" + std::to_string(current_speed_) + "}";
}

void MotorController::InitializeTools() {
    auto& mcp_server = McpServer::GetInstance();

    ESP_LOGI(TAG, "开始注册电机 MCP工具...");

    mcp_server.AddTool("self.motor.move",
                       "[调试工具] 纯电机移动，不带动臂协调。仅用于硬件测试和标定。日常行走、转弯请用 self.robot.move。action参数: forward(前进), backward(后退), turn_left(左转), turn_right(右转)。speed参数: 速度(0-1000)，默认400。duration参数: 持续时间(毫秒)，范围100-10000，默认2000ms。工具会立即返回，电机任务会在后台执行并自动停止。",
                       PropertyList({
                           Property("action", kPropertyTypeString, "forward"),
                           Property("speed", kPropertyTypeInteger, 400, 0, 1000),
                           Property("duration", kPropertyTypeInteger, 2000, 100, 10000)
                       }),
                       [this](const PropertyList& properties) -> ReturnValue {
                           std::string action = properties["action"].value<std::string>();
                           int speed = properties["speed"].value<int>();
                           int duration = properties["duration"].value<int>();

                           Action motor_action = Action::kStop;
                           if (action == "forward") {
                               motor_action = Action::kForward;
                           } else if (action == "backward") {
                               motor_action = Action::kBackward;
                           } else if (action == "turn_left") {
                               motor_action = Action::kTurnLeft;
                           } else if (action == "turn_right") {
                               motor_action = Action::kTurnRight;
                           } else {
                               return "无效的动作类型，可选值: forward, backward, turn_left, turn_right";
                           }

                           if (!Move(motor_action, speed, duration)) {
                               return "电机尚未初始化，无法执行动作";
                           }

                           return "小车已开始执行 " + action + "，持续 " +
                                  std::to_string(ClampDuration(motor_action, duration)) + "ms";
                       });

    mcp_server.AddTool("self.motor.stop",
                       "立即停止小车",
                       PropertyList(),
                       [this](const PropertyList&) -> ReturnValue {
                           Stop();
                           return "小车已停止";
                       });

    mcp_server.AddTool("self.motor.get_status",
                       "获取小车电机当前状态，返回 action、moving、speed",
                       PropertyList(),
                       [this](const PropertyList&) -> ReturnValue {
                           return GetStatusJson();
                       });

    ESP_LOGI(TAG, "电机 MCP工具注册完成");
}
