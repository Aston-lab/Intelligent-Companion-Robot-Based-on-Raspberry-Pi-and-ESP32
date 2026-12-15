#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "servo_controller.h"
#include "led/single_led.h"
#include "assets/lang_config.h"

#include <wifi_manager.h>
#include <ssid_manager.h>
#include <esp_log.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>

#include "motor_controller.h"
#include "tjc_display_controller.h"
#include "robot_controller.h"
#include "ultrasonic_sensor.h"


#ifdef SH1106
#include <esp_lcd_panel_sh1106.h>
#endif

#define TAG "BreadCompactWifiWithServo"

class BreadCompactWifiWithServoBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t display_i2c_bus_;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    Display *display_ = nullptr;
    Button boot_button_;
    Button touch_button_;
    Button volume_up_button_;
    Button volume_down_button_;
    ServoController *head_servo_;
    ServoController *left_arm_servo_;
    ServoController *right_arm_servo_;
    MotorController *motor_controller_;
    UltrasonicSensor *ultrasonic_sensor_;
    RobotController *robot_controller_;
    TjcDisplayController *tjc_display_controller_;

    void InitializeDisplayI2c() {
        i2c_master_bus_config_t bus_config = {
            .i2c_port = (i2c_port_t)0,
            .sda_io_num = DISPLAY_SDA_PIN,
            .scl_io_num = DISPLAY_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags = {.enable_internal_pullup = 1},
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &display_i2c_bus_));
    }

    void InitializeSsd1306Display() {
        esp_lcd_panel_io_i2c_config_t io_config = {
            .dev_addr = 0x3C,
            .control_phase_bytes = 1,
            .dc_bit_offset = 6,
            .lcd_cmd_bits = 8,
            .lcd_param_bits = 8,
            .scl_speed_hz = 400 * 1000,
        };
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c_v2(display_i2c_bus_, &io_config, &panel_io_));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = -1;
        panel_config.bits_per_pixel = 1;

        esp_lcd_panel_ssd1306_config_t ssd1306_config = {
            .height = static_cast<uint8_t>(DISPLAY_HEIGHT),
        };
        panel_config.vendor_config = &ssd1306_config;

#ifdef SH1106
        ESP_ERROR_CHECK(esp_lcd_new_panel_sh1106(panel_io_, &panel_config, &panel_));
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(panel_io_, &panel_config, &panel_));
#endif

        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        if (esp_lcd_panel_init(panel_) != ESP_OK) {
            display_ = new NoDisplay();
            return;
        }
        ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_, false));
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));
        display_ = new OledDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting && !WifiManager::GetInstance().IsConnected()) {
                SsidManager::GetInstance().Clear();
                EnterWifiConfigMode();
            }
            app.ToggleChatState();
        });

        touch_button_.OnPressDown([this]() {
            Application::GetInstance().StartListening();
        });
        touch_button_.OnPressUp([this]() {
            Application::GetInstance().StopListening();
        });

        volume_up_button_.OnClick([this]() {
            auto codec = GetAudioCodec();
            auto vol = codec->output_volume() + 10;
            if (vol > 100) vol = 100;
            codec->SetOutputVolume(vol);
            GetDisplay()->ShowNotification(Lang::Strings::VOLUME + std::to_string(vol));
        });
        volume_up_button_.OnLongPress([this]() {
            GetAudioCodec()->SetOutputVolume(100);
            GetDisplay()->ShowNotification(Lang::Strings::MAX_VOLUME);
        });

        volume_down_button_.OnClick([this]() {
            auto codec = GetAudioCodec();
            auto vol = codec->output_volume() - 10;
            if (vol < 0) vol = 0;
            codec->SetOutputVolume(vol);
            GetDisplay()->ShowNotification(Lang::Strings::VOLUME + std::to_string(vol));
        });
        volume_down_button_.OnLongPress([this]() {
            GetAudioCodec()->SetOutputVolume(0);
            GetDisplay()->ShowNotification(Lang::Strings::MUTED);
        });
    }

    void InitializeServos() {
        ESP_LOGI(TAG, "初始化三个SG90舵机控制器");

        // 头部舵机: LEDC_CHANNEL_0, LEDC_TIMER_0
        // 注意: 电机已占用 LEDC_CHANNEL_1/2 (TIMER_1)，舵机使用 TIMER_0 避免冲突
        ServoController::Config head_config;
        head_config.gpio = HEAD_SERVO_GPIO;
        head_config.ledc_channel = LEDC_CHANNEL_0;
        head_config.ledc_timer = LEDC_TIMER_0;
        head_config.name = "head";
        head_config.min_angle = HEAD_SERVO_MIN_DEGREE;
        head_config.max_angle = HEAD_SERVO_MAX_DEGREE;
        head_config.center_angle = HEAD_SERVO_CENTER_DEGREE;
        head_config.reverse = HEAD_SERVO_REVERSE;
        head_config.min_pulsewidth_us = HEAD_SERVO_MIN_PULSEWIDTH_US;
        head_config.max_pulsewidth_us = HEAD_SERVO_MAX_PULSEWIDTH_US;
        head_config.max_speed_degree_per_sec = HEAD_SERVO_MAX_SPEED;

        head_servo_ = new ServoController(head_config);
        if (!head_servo_->Initialize()) {
            ESP_LOGE(TAG, "头部舵机初始化失败");
            delete head_servo_;
            head_servo_ = nullptr;
        }

        // 左臂舵机: LEDC_CHANNEL_3
        ServoController::Config left_config;
        left_config.gpio = LEFT_ARM_SERVO_GPIO;
        left_config.ledc_channel = LEDC_CHANNEL_3;
        left_config.ledc_timer = LEDC_TIMER_2;  // 与头部舵机分离定时器，避免重复配置干扰电机
        left_config.name = "left_arm";
        left_config.min_angle = LEFT_ARM_SERVO_MIN_DEGREE;
        left_config.max_angle = LEFT_ARM_SERVO_MAX_DEGREE;
        left_config.center_angle = LEFT_ARM_SERVO_CENTER_DEGREE;
        left_config.reverse = LEFT_ARM_SERVO_REVERSE;
        left_config.min_pulsewidth_us = LEFT_ARM_SERVO_MIN_PULSEWIDTH_US;
        left_config.max_pulsewidth_us = LEFT_ARM_SERVO_MAX_PULSEWIDTH_US;
        left_config.max_speed_degree_per_sec = LEFT_ARM_SERVO_MAX_SPEED;

        left_arm_servo_ = new ServoController(left_config);
        if (!left_arm_servo_->Initialize()) {
            ESP_LOGE(TAG, "左臂舵机初始化失败");
            delete left_arm_servo_;
            left_arm_servo_ = nullptr;
        }

        // 右臂舵机: LEDC_CHANNEL_4
        ServoController::Config right_config;
        right_config.gpio = RIGHT_ARM_SERVO_GPIO;
        right_config.ledc_channel = LEDC_CHANNEL_4;
        right_config.ledc_timer = LEDC_TIMER_2;  // 与头部舵机分离定时器，避免重复配置干扰电机
        right_config.name = "right_arm";
        right_config.min_angle = RIGHT_ARM_SERVO_MIN_DEGREE;
        right_config.max_angle = RIGHT_ARM_SERVO_MAX_DEGREE;
        right_config.center_angle = RIGHT_ARM_SERVO_CENTER_DEGREE;
        right_config.reverse = RIGHT_ARM_SERVO_REVERSE;
        right_config.min_pulsewidth_us = RIGHT_ARM_SERVO_MIN_PULSEWIDTH_US;
        right_config.max_pulsewidth_us = RIGHT_ARM_SERVO_MAX_PULSEWIDTH_US;
        right_config.max_speed_degree_per_sec = RIGHT_ARM_SERVO_MAX_SPEED;

        right_arm_servo_ = new ServoController(right_config);
        if (!right_arm_servo_->Initialize()) {
            ESP_LOGE(TAG, "右臂舵机初始化失败");
            delete right_arm_servo_;
            right_arm_servo_ = nullptr;
        }

        // 头部舵机动作完成时闪灯（保留原有行为）
        if (head_servo_ != nullptr) {
            head_servo_->SetOnMoveCompleteCallback([this]() {
                gpio_set_level(BUILTIN_LED_GPIO, 1);
                vTaskDelay(pdMS_TO_TICKS(100));
                gpio_set_level(BUILTIN_LED_GPIO, 0);
            });
        }
    }

    void InitializeMotorController() {
        ESP_LOGI(TAG, "初始化电机控制器");
        motor_controller_ = new MotorController();
        if (!motor_controller_->Initialize()) {
            delete motor_controller_;
            motor_controller_ = nullptr;
        }
    }

    void InitializeUltrasonicSensor() {
        ESP_LOGI(TAG, "初始化 HC-SR04 超声波传感器");
        ultrasonic_sensor_ = new UltrasonicSensor(
            ULTRASONIC_TRIG_GPIO,
            ULTRASONIC_ECHO_GPIO,
            ULTRASONIC_TIMEOUT_US,
            ULTRASONIC_MEASURE_INTERVAL_MS
        );
        if (!ultrasonic_sensor_->Initialize()) {
            ESP_LOGE(TAG, "超声波传感器初始化失败");
            delete ultrasonic_sensor_;
            ultrasonic_sensor_ = nullptr;
        }
    }

    void InitializeRobotController() {
        ESP_LOGI(TAG, "初始化机器人组合控制器");

        RobotController::Config config;
        config.motor = motor_controller_;
        config.head = head_servo_;
        config.left_arm = left_arm_servo_;
        config.right_arm = right_arm_servo_;
        config.ultrasonic = ultrasonic_sensor_;

        robot_controller_ = new RobotController(config);
        if (!robot_controller_->Initialize()) {
            ESP_LOGE(TAG, "机器人控制器初始化失败");
            delete robot_controller_;
            robot_controller_ = nullptr;
            return;
        }

        // 注册 MCP 工具（必须在 McpServer::AddCommonTools() 之前调用）
        robot_controller_->InitializeTools();
        if (motor_controller_) motor_controller_->InitializeTools();
        if (head_servo_) head_servo_->InitializeTools("self.head");
        if (left_arm_servo_) left_arm_servo_->InitializeTools("self.left_arm");
        if (right_arm_servo_) right_arm_servo_->InitializeTools("self.right_arm");
    }

    void InitializeTjcDisplay() {
        ESP_LOGI(TAG, "初始化TJC串口屏");
        tjc_display_controller_ = new TjcDisplayController(TJC_TXD_PIN, TJC_RXD_PIN);
        if (!tjc_display_controller_->Initialize()) {
            delete tjc_display_controller_;
            tjc_display_controller_ = nullptr;
            return;
        }
        // 注册 MCP 工具（必须在 McpServer::AddCommonTools() 之前调用）
        tjc_display_controller_->InitializeTools();
    }

public:
    BreadCompactWifiWithServoBoard() :
        boot_button_(BOOT_BUTTON_GPIO),
        touch_button_(TOUCH_BUTTON_GPIO),
        volume_up_button_(VOLUME_UP_BUTTON_GPIO),
        volume_down_button_(VOLUME_DOWN_BUTTON_GPIO),
        head_servo_(nullptr),
        left_arm_servo_(nullptr),
        right_arm_servo_(nullptr),
        motor_controller_(nullptr),
        ultrasonic_sensor_(nullptr),
        robot_controller_(nullptr),
        tjc_display_controller_(nullptr)
    {
        InitializeDisplayI2c();
        InitializeSsd1306Display();
        InitializeButtons();
        InitializeServos();
        InitializeMotorController();
        InitializeUltrasonicSensor();
        InitializeRobotController();
        InitializeTjcDisplay();
    }

    virtual ~BreadCompactWifiWithServoBoard() {
        // 先停止 robot_controller_（它依赖 servos/motor/ultrasonic）
        if (robot_controller_) delete robot_controller_;
        if (ultrasonic_sensor_) delete ultrasonic_sensor_;
        if (head_servo_) delete head_servo_;
        if (left_arm_servo_) delete left_arm_servo_;
        if (right_arm_servo_) delete right_arm_servo_;
        if (motor_controller_) delete motor_controller_;
        if (tjc_display_controller_) delete tjc_display_controller_;
    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }
};

DECLARE_BOARD(BreadCompactWifiWithServoBoard);