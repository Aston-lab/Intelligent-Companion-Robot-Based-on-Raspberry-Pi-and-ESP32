// #include "led_controller.h"

// //补
// #include "mcp_server.h"

// static const char *TAG = "LED_CTRL";

// LedController::LedController() : is_initialized_(false), is_on_(false) {
// }

// LedController::~LedController() {
//     if (is_initialized_) {
//         gpio_reset_pin(LED_GPIO_PIN);
//     }
// }

// bool LedController::Initialize() {
//     if (is_initialized_) {
//         return true;
//     }

//     ESP_LOGI(TAG, "正在初始化LED (引脚: %d)", LED_GPIO_PIN);

//     // 1. 配置GPIO
//     gpio_config_t io_conf = {};
//     io_conf.intr_type = GPIO_INTR_DISABLE;
//     io_conf.mode = GPIO_MODE_OUTPUT;
//     io_conf.pin_bit_mask = (1ULL << LED_GPIO_PIN);
//     io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
//     io_conf.pull_up_en = GPIO_PULLUP_ENABLE;

//     esp_err_t ret = gpio_config(&io_conf);
//     if (ret != ESP_OK) {
//         ESP_LOGE(TAG, "GPIO配置失败: %s", esp_err_to_name(ret));
//         return false;
//     }

//     // 2. 默认关闭LED
//     TurnOff();

//     is_initialized_ = true;
//     ESP_LOGI(TAG, "LED初始化完成");
    
//     // 测试：初始化后自动点亮2秒，然后熄灭，证明硬件工作正常
//     TurnOn();
//     vTaskDelay(pdMS_TO_TICKS(2000));
//     TurnOff();

//     return true;
// }

// void LedController::TurnOn() {
//     if (!is_initialized_) return;
    
//     gpio_set_level(LED_GPIO_PIN, 1);
//     is_on_ = true;
//     ESP_LOGI(TAG, "LED 已打开");
// }

// void LedController::TurnOff() {
//     if (!is_initialized_) return;
    
//     gpio_set_level(LED_GPIO_PIN, 0);
//     is_on_ = false;
//     ESP_LOGI(TAG, "LED 已关闭");
// }

// void LedController::Toggle() {
//     if (is_on_) {
//         TurnOff();
//     } else {
//         TurnOn();
//     }
// }

// void LedController::InitializeTools() {
//     auto& mcp_server = McpServer::GetInstance();

//     ESP_LOGI(TAG, "开始注册LED MCP工具...");

//     // 打开LED
//     mcp_server.AddTool("self.led.turn_on",
//                        "打开LED灯",
//                        PropertyList(),
//                        [this](const PropertyList& properties) -> ReturnValue {
//                            TurnOn();
//                            return "LED已打开";
//                        });

//     // 关闭LED
//     mcp_server.AddTool("self.led.turn_off",
//                        "关闭LED灯",
//                        PropertyList(),
//                        [this](const PropertyList& properties) -> ReturnValue {
//                            TurnOff();
//                            return "LED已关闭";
//                        });

//     // 切换LED
//     mcp_server.AddTool("self.led.toggle",
//                        "切换LED状态（开/关）",
//                        PropertyList(),
//                        [this](const PropertyList& properties) -> ReturnValue {
//                            Toggle();
//                            return is_on_ ? "LED已打开" : "LED已关闭";
//                        });

//     // 获取状态
//     mcp_server.AddTool("self.led.get_status",
//                        "获取LED当前状态",
//                        PropertyList(),
//                        [this](const PropertyList& properties) -> ReturnValue {
//                            return is_on_ ? "LED当前是打开状态" : "LED当前是关闭状态";
//                        });

//     ESP_LOGI(TAG, "LED MCP工具注册完成");
// }