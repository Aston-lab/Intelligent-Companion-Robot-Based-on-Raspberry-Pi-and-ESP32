#include "motor_controller.h"

#include "mcp_server.h"

static const char *TAG = "MOTOR_CTRL";

MotorController::MotorController()
    : is_initialized_(false),
      channel_left_(LEDC_CHANNEL_1),
      channel_right_(LEDC_CHANNEL_2) {}

MotorController::~MotorController() {
    Stop();
}

bool MotorController::Initialize() {
    if (is_initialized_) return true;

    ESP_LOGI(TAG, "初始化电机控制器...");

    InitGPIO();
    InitPWM();

    Stop();

    is_initialized_ = true;

    ESP_LOGI(TAG, "电机初始化完成");

    // 上电测试：前进2秒
    Forward(300);
    vTaskDelay(pdMS_TO_TICKS(2000));
    Stop();


//     // 测试左电机后退
// gpio_set_level(MOTOR_BIN1, 1); gpio_set_level(MOTOR_BIN2, 0);
// SetSpeed(300, 0);
// vTaskDelay(pdMS_TO_TICKS(2000));
// Stop();

// 测试右电机后退
gpio_set_level(MOTOR_AIN1, 1); gpio_set_level(MOTOR_AIN2, 0);
SetSpeed(0, 300);
vTaskDelay(pdMS_TO_TICKS(2000));
Stop();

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
    ledc_timer_config(&timer);

    ledc_channel_config_t chA = {
        .gpio_num = MOTOR_PWMA,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = channel_right_,
        .timer_sel = LEDC_TIMER_1,
        .duty = 0
    };

    ledc_channel_config_t chB = {
        .gpio_num = MOTOR_PWMB,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = channel_left_,
        .timer_sel = LEDC_TIMER_1,
        .duty = 0
    };

    ledc_channel_config(&chA);
    ledc_channel_config(&chB);
}

void MotorController::SetSpeed(uint32_t left, uint32_t right) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, channel_left_, left);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, channel_left_);

    ledc_set_duty(LEDC_LOW_SPEED_MODE, channel_right_, right);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, channel_right_);
}

// ===== 动作 =====

void MotorController::Forward(uint32_t speed) {
    ESP_LOGI(TAG, "前进");

    // 左电机
    gpio_set_level(MOTOR_BIN1, 0);
    gpio_set_level(MOTOR_BIN2, 1);

    // 右电机
    gpio_set_level(MOTOR_AIN1, 0);
    gpio_set_level(MOTOR_AIN2, 1);

    SetSpeed(speed, speed);
}

void MotorController::Backward(uint32_t speed) {
    ESP_LOGI(TAG, "后退");

    gpio_set_level(MOTOR_BIN1, 1);
    gpio_set_level(MOTOR_BIN2, 0);

    gpio_set_level(MOTOR_AIN1, 1);
    gpio_set_level(MOTOR_AIN2, 0);

    SetSpeed(speed, speed);
}

void MotorController::TurnLeft(uint32_t speed) {
    ESP_LOGI(TAG, "左转");

    // 左慢右快
    gpio_set_level(MOTOR_BIN1, 0);
    gpio_set_level(MOTOR_BIN2, 1);

    gpio_set_level(MOTOR_AIN1, 0);
    gpio_set_level(MOTOR_AIN2, 1);

    SetSpeed(speed / 3, speed);
}

void MotorController::TurnRight(uint32_t speed) {
    ESP_LOGI(TAG, "右转");

    gpio_set_level(MOTOR_BIN1, 0);
    gpio_set_level(MOTOR_BIN2, 1);

    gpio_set_level(MOTOR_AIN1, 0);
    gpio_set_level(MOTOR_AIN2, 1);

    SetSpeed(speed, speed / 3);
}

void MotorController::Stop() {
    ESP_LOGI(TAG, "停止");

    SetSpeed(0, 0);
}

//mcp
void MotorController::InitializeTools() {
    auto& mcp_server = McpServer::GetInstance();

    ESP_LOGI(TAG, "开始注册电机 MCP工具...");

    // 通用移动工具
    mcp_server.AddTool("self.motor.move",
                       "控制小车移动。action参数: forward(前进), backward(后退), turn_left(左转), turn_right(右转)。speed参数: 速度(0-1000)，默认400。duration参数: 持续时间(毫秒)，前进/后退默认2000ms，左转/右转默认1500ms",
                       PropertyList({
                           Property("action", kPropertyTypeString, "forward"),
                           Property("speed", kPropertyTypeInteger, 400, 0, 1000),
                           Property("duration", kPropertyTypeInteger, 2000, 100, 10000)
                       }),
                       [this](const PropertyList& properties) -> ReturnValue {
                           std::string action = properties["action"].value<std::string>();
                           int speed = properties["speed"].value<int>();
                           int duration = properties["duration"].value<int>();
                           std::string result;
                           
                           if (action == "forward") {
                               Forward(speed);
                               vTaskDelay(pdMS_TO_TICKS(duration));
                               Stop();
                               result = "小车前进完成";
                           } else if (action == "backward") {
                               Backward(speed);
                               vTaskDelay(pdMS_TO_TICKS(duration));
                               Stop();
                               result = "小车后退完成";
                           } else if (action == "turn_left") {
                               TurnLeft(speed);
                               vTaskDelay(pdMS_TO_TICKS(duration));
                               Stop();
                               result = "小车左转完成";
                           } else if (action == "turn_right") {
                               TurnRight(speed);
                               vTaskDelay(pdMS_TO_TICKS(duration));
                               Stop();
                               result = "小车右转完成";
                           } else {
                               return "无效的动作类型，可选值: forward, backward, turn_left, turn_right";
                           }
                           
                           return result;
                       });

    // 停止工具
    mcp_server.AddTool("self.motor.stop",
                       "立即停止小车",
                       PropertyList(),
                       [this](const PropertyList&) -> ReturnValue {
                           Stop();
                           return "小车已停止";
                       });

    ESP_LOGI(TAG, "电机 MCP工具注册完成");
}