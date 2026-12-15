#include "servo_controller.h"
#include <esp_log.h>
#include <cmath>
#include <cstring>
#include <string>

#define TAG "ServoController"

ServoController::ServoController(gpio_num_t servo_pin,
                                 ledc_channel_t ledc_channel,
                                 ledc_timer_t ledc_timer,
                                 const char* servo_name)
    : servo_pin_(servo_pin)
    , ledc_channel_(ledc_channel)
    , ledc_timer_(ledc_timer)
    , servo_name_(servo_name)
    , min_angle_(SERVO_MIN_DEGREE)
    , max_angle_(SERVO_MAX_DEGREE)
    , center_angle_(SERVO_DEFAULT_ANGLE)
    , reverse_(false)
    , min_pulsewidth_us_(SERVO_MIN_PULSEWIDTH_US)
    , max_pulsewidth_us_(SERVO_MAX_PULSEWIDTH_US)
    , max_speed_degree_per_sec_(SERVO_MAX_SPEED_DEGREE_PER_SEC)
    , current_angle_(SERVO_DEFAULT_ANGLE)
    , target_angle_(SERVO_DEFAULT_ANGLE)
    , is_moving_(false)
    , is_sweeping_(false)
    , stop_requested_(false)
    , servo_task_handle_(nullptr)
    , command_queue_(nullptr)
    , on_move_complete_callback_(nullptr) {
    NormalizeConfig();
}

ServoController::ServoController(const Config& config)
    : servo_pin_(config.gpio)
    , ledc_channel_(config.ledc_channel)
    , ledc_timer_(config.ledc_timer)
    , servo_name_(config.name)
    , min_angle_(config.min_angle)
    , max_angle_(config.max_angle)
    , center_angle_(config.center_angle)
    , reverse_(config.reverse)
    , min_pulsewidth_us_(config.min_pulsewidth_us)
    , max_pulsewidth_us_(config.max_pulsewidth_us)
    , max_speed_degree_per_sec_(config.max_speed_degree_per_sec)
    , current_angle_(config.center_angle)
    , target_angle_(config.center_angle)
    , is_moving_(false)
    , is_sweeping_(false)
    , stop_requested_(false)
    , servo_task_handle_(nullptr)
    , command_queue_(nullptr)
    , on_move_complete_callback_(nullptr) {
    NormalizeConfig();
}

ServoController::~ServoController() {
    Stop();
    if (servo_task_handle_ != nullptr) {
        vTaskDelete(servo_task_handle_);
    }
    if (command_queue_ != nullptr) {
        vQueueDelete(command_queue_);
    }
}

bool ServoController::Initialize() {
    if (servo_pin_ == GPIO_NUM_NC) {
        ESP_LOGW(TAG, "%s 舵机 GPIO 未配置，跳过初始化", servo_name_);
        return false;
    }

    ESP_LOGI(TAG,
             "初始化舵机控制器: %s, GPIO=%d, LEDC通道=%d, 定时器=%d, 范围=%d~%d, 中位=%d, 反向=%s, 脉宽=%d~%dus",
             servo_name_, servo_pin_, ledc_channel_, ledc_timer_,
             min_angle_, max_angle_, center_angle_, reverse_ ? "true" : "false",
             min_pulsewidth_us_, max_pulsewidth_us_);
    
    // 配置LEDC定时器 (ESP32-S3最大支持14位分辨率)
    ledc_timer_config_t timer_config = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_14_BIT,
        .timer_num = ledc_timer_,
        .freq_hz = 50, // 50Hz for servo
        .clk_cfg = LEDC_AUTO_CLK
    };
    
    esp_err_t ret = ledc_timer_config(&timer_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "LEDC定时器配置失败: %s", esp_err_to_name(ret));
        return false;
    }
    
    // 配置LEDC通道
    ledc_channel_config_t channel_config = {
        .gpio_num = servo_pin_,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = ledc_channel_,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = ledc_timer_,
        .duty = 0,
        .hpoint = 0
    };
    
    ret = ledc_channel_config(&channel_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "LEDC通道配置失败: %s", esp_err_to_name(ret));
        return false;
    }
    
    // 创建命令队列
    command_queue_ = xQueueCreate(10, sizeof(ServoCommand));
    if (command_queue_ == nullptr) {
        ESP_LOGE(TAG, "创建命令队列失败");
        return false;
    }
    
    // 创建舵机控制任务
    BaseType_t task_ret = xTaskCreate(
        ServoTask,
        "servo_task",
        4096,
        this,
        5,
        &servo_task_handle_
    );
    
    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "创建舵机任务失败");
        return false;
    }
    
    // 设置初始位置
    WriteAngle(current_angle_);
    
    ESP_LOGI(TAG, "%s 舵机控制器初始化成功", servo_name_);
    return true;
}

void ServoController::InitializeTools(const char* tool_prefix) {
    auto& mcp_server = McpServer::GetInstance();
    std::string prefix = tool_prefix ? tool_prefix : "self.servo";
    if (prefix.empty()) {
        prefix = "self.servo";
    }

    // 根据 servo_name_ 生成中文标签，让 LLM 理解是哪个部位
    std::string label = "舵机";
    if (servo_name_ != nullptr) {
        if (strcmp(servo_name_, "head") == 0) label = "头部";
        else if (strcmp(servo_name_, "left_arm") == 0) label = "左臂";
        else if (strcmp(servo_name_, "right_arm") == 0) label = "右臂";
    }

    std::string range_hint = std::to_string(min_angle_) + "°~" + std::to_string(max_angle_)
        + "°，中心" + std::to_string(center_angle_) + "°";

    bool is_head = (label == "头部");
    std::string sweep_desc;
    if (is_head) {
        sweep_desc = "头部左右摆动观察周围环境（摄像头随头部转动扩大视野）。"
                     "在安全范围内来回摆动，可用于巡检模式中观察房间。"
                     "min_angle: 最小角度; max_angle: 最大角度; speed: 单程摆动时间，毫秒(100-5000ms)。";
    } else {
        sweep_desc = label + "在安全范围内来回摆动，可用于打招呼或表达情绪。"
                     "min_angle: 最小角度; max_angle: 最大角度; speed: 单程摆动时间，毫秒(100-5000ms)。";
    }

    ESP_LOGI(TAG, "开始注册舵机MCP工具: %s", prefix.c_str());

    mcp_server.AddTool(prefix + std::string(".set_angle"),
                       "设置" + label + "角度。角度会被限制在安全范围内(" + range_hint + ")。",
                       PropertyList({Property("angle", kPropertyTypeInteger, center_angle_, min_angle_, max_angle_)}),
                       [this, label](const PropertyList& properties) -> ReturnValue {
                           int angle = properties["angle"].value<int>();
                           SetAngle(angle);
                           return label + "舵机设置到 " + std::to_string(angle) + " 度";
                       });

    mcp_server.AddTool(prefix + std::string(".sweep"),
                       sweep_desc,
                       PropertyList({Property("min_angle", kPropertyTypeInteger, min_angle_, min_angle_, max_angle_ - 1),
                                     Property("max_angle", kPropertyTypeInteger, max_angle_, min_angle_ + 1, max_angle_),
                                     Property("speed", kPropertyTypeInteger, 1000, 100, 5000)}),
                       [this](const PropertyList& properties) -> ReturnValue {
                           int min_angle = properties["min_angle"].value<int>();
                           int max_angle = properties["max_angle"].value<int>();
                           int speed = properties["speed"].value<int>();
                           SweepBetween(min_angle, max_angle, speed);
                           return "开始摆动: " + std::to_string(min_angle) + "° - " +
                                  std::to_string(max_angle) + "°";
                       });

    mcp_server.AddTool(prefix + std::string(".stop"),
                       "立即停止" + label + "运动",
                       PropertyList(),
                       [this](const PropertyList& properties) -> ReturnValue {
                           Stop();
                           return "舵机已停止";
                       });

    mcp_server.AddTool(prefix + std::string(".reset"),
                       "将" + label + "复位到标定中心位置(" + std::to_string(center_angle_) + "°)",
                       PropertyList(),
                       [this](const PropertyList& properties) -> ReturnValue {
                           Reset();
                           return "舵机已复位到中心位置(" + std::to_string(center_angle_) + "度)";
                       });

    ESP_LOGI(TAG, "舵机MCP工具注册完成");
}

void ServoController::SetAngle(int angle) {
    if (command_queue_ == nullptr) {
        ESP_LOGW(TAG, "%s 舵机未初始化，忽略设置角度命令", servo_name_);
        return;
    }

    if (!IsValidAngle(angle)) {
        ESP_LOGW(TAG, "无效角度: %d，将限制在有效范围内", angle);
        angle = ConstrainAngle(angle);
    }
    
    ServoCommand cmd = {CMD_SET_ANGLE, angle, 0, 0};
    xQueueSend(command_queue_, &cmd, portMAX_DELAY);
}

void ServoController::SweepBetween(int min_angle, int max_angle, int speed_ms) {
    if (command_queue_ == nullptr) {
        ESP_LOGW(TAG, "%s 舵机未初始化，忽略扫描命令", servo_name_);
        return;
    }

    if (!IsValidAngle(min_angle) || !IsValidAngle(max_angle)) {
        ESP_LOGW(TAG, "扫描角度范围无效: %d - %d", min_angle, max_angle);
        return;
    }
    
    if (min_angle >= max_angle) {
        ESP_LOGW(TAG, "最小角度必须小于最大角度");
        return;
    }
    
    ServoCommand cmd = {CMD_SWEEP, min_angle, max_angle, speed_ms};
    xQueueSend(command_queue_, &cmd, portMAX_DELAY);
}

void ServoController::Stop() {
    stop_requested_ = true;
    if (command_queue_ == nullptr) {
        return;
    }
    ServoCommand cmd = {CMD_STOP, 0, 0, 0};
    xQueueSend(command_queue_, &cmd, 0); // 不等待，立即发送停止命令
}

void ServoController::Reset() {
    if (command_queue_ == nullptr) {
        ESP_LOGW(TAG, "%s 舵机未初始化，忽略复位命令", servo_name_);
        return;
    }

    ServoCommand cmd = {CMD_RESET, center_angle_, 0, 0};
    xQueueSend(command_queue_, &cmd, portMAX_DELAY);
}

void ServoController::WriteAngle(int angle) {
    angle = ConstrainAngle(angle);
    uint32_t compare_value = AngleToCompare(angle);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ledc_channel_, compare_value);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ledc_channel_);
    current_angle_ = angle;
}

uint32_t ServoController::AngleToCompare(int angle) {
    int output_angle = ConstrainAngle(angle);
    if (reverse_) {
        output_angle = min_angle_ + max_angle_ - output_angle;
    }

    const int logical_range = SERVO_MAX_DEGREE - SERVO_MIN_DEGREE;
    float ratio = 0.0f;
    if (logical_range > 0) {
        ratio = static_cast<float>(output_angle - SERVO_MIN_DEGREE) / logical_range;
    }

    int pulse_width_us = min_pulsewidth_us_ +
        static_cast<int>((max_pulsewidth_us_ - min_pulsewidth_us_) * ratio);

    float duty_cycle = static_cast<float>(pulse_width_us) / SERVO_TIMEBASE_PERIOD;
    return static_cast<uint32_t>(duty_cycle * 16383); // 14-bit resolution (2^14 - 1)
}

bool ServoController::IsValidAngle(int angle) const {
    return angle >= min_angle_ && angle <= max_angle_;
}

int ServoController::ConstrainAngle(int angle) const {
    if (angle < min_angle_) return min_angle_;
    if (angle > max_angle_) return max_angle_;
    return angle;
}

void ServoController::NormalizeConfig() {
    if (servo_name_ == nullptr) {
        servo_name_ = "servo";
    }

    if (min_angle_ < SERVO_MIN_DEGREE) {
        min_angle_ = SERVO_MIN_DEGREE;
    }
    if (max_angle_ > SERVO_MAX_DEGREE) {
        max_angle_ = SERVO_MAX_DEGREE;
    }
    if (min_angle_ >= max_angle_) {
        min_angle_ = SERVO_MIN_DEGREE;
        max_angle_ = SERVO_MAX_DEGREE;
    }

    if (min_pulsewidth_us_ <= 0 || max_pulsewidth_us_ <= min_pulsewidth_us_) {
        min_pulsewidth_us_ = SERVO_MIN_PULSEWIDTH_US;
        max_pulsewidth_us_ = SERVO_MAX_PULSEWIDTH_US;
    }

    center_angle_ = ConstrainAngle(center_angle_);
    current_angle_ = center_angle_;
    target_angle_ = center_angle_;

    if (max_speed_degree_per_sec_ <= 0) {
        max_speed_degree_per_sec_ = SERVO_MAX_SPEED_DEGREE_PER_SEC;
    }
}

void ServoController::ServoTask(void* parameter) {
    ServoController* controller = static_cast<ServoController*>(parameter);
    controller->ProcessCommands();
}

void ServoController::ProcessCommands() {
    ServoCommand cmd;
    
    while (true) {
        if (xQueueReceive(command_queue_, &cmd, pdMS_TO_TICKS(100)) == pdTRUE) {
            if (stop_requested_ && cmd.type != CMD_STOP) {
                continue; // 忽略非停止命令
            }
            
            switch (cmd.type) {
                case CMD_SET_ANGLE:
                    ExecuteSetAngle(cmd.param1);
                    break;
                    
                case CMD_SWEEP:
                    ExecuteSweep(cmd.param1, cmd.param2, cmd.param3);
                    break;
                    
                case CMD_STOP:
                    is_moving_ = false;
                    is_sweeping_ = false;
                    stop_requested_ = false;
                    ESP_LOGI(TAG, "舵机停止");
                    break;
                    
                case CMD_RESET:
                    ExecuteSetAngle(cmd.param1);
                    break;
            }
        }
    }
}

void ServoController::ExecuteSetAngle(int angle) {
    ESP_LOGI(TAG, "设置舵机角度: %d度", angle);
    is_moving_ = true;
    SmoothMoveTo(angle, 500);
    is_moving_ = false;

    if (on_move_complete_callback_) {
        on_move_complete_callback_();
    }
}

void ServoController::ExecuteSweep(int min_angle, int max_angle, int speed_ms) {
    ESP_LOGI(TAG, "开始扫描模式: %d度 - %d度，速度: %dms", min_angle, max_angle, speed_ms);

    is_sweeping_ = true;
    is_moving_ = true;

    bool direction = true; // true = 向最大角度，false = 向最小角度

    while (is_sweeping_ && !stop_requested_) {
        int target = direction ? max_angle : min_angle;
        SmoothMoveTo(target, speed_ms);

        if (stop_requested_) break;

        direction = !direction;
        vTaskDelay(pdMS_TO_TICKS(100)); // 短暂停顿
    }

    is_sweeping_ = false;
    is_moving_ = false;

    ESP_LOGI(TAG, "扫描模式结束");

    if (on_move_complete_callback_) {
        on_move_complete_callback_();
    }
}

void ServoController::SmoothMoveTo(int target_angle, int speed_ms) {
    target_angle = ConstrainAngle(target_angle);

    if (target_angle == current_angle_) {
        return; // 已经在目标位置
    }

    int start_angle = current_angle_;
    int angle_diff = target_angle - start_angle;
    int steps = abs(angle_diff);

    if (steps == 0) return;

    int delay_per_step = speed_ms / steps;
    // 根据最大转速计算最小步间隔，确保不超过 MAX_SPEED
    int min_delay = 1000 / max_speed_degree_per_sec_;
    if (min_delay < 10) min_delay = 10; // FreeRTOS 最小调度精度
    if (delay_per_step < min_delay) delay_per_step = min_delay;

    for (int i = 1; i <= steps && !stop_requested_; i++) {
        int current_step_angle = start_angle + (angle_diff * i) / steps;
        WriteAngle(current_step_angle);
        vTaskDelay(pdMS_TO_TICKS(delay_per_step));
    }

    // 确保到达精确位置
    if (!stop_requested_) {
        WriteAngle(target_angle);
    }
}
