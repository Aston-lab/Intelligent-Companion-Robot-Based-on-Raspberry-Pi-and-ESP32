#include "tjc_display_controller.h"

static const char *TAG = "TJC_DISPLAY";

// 串口配置
#define TJC_UART_PORT      UART_NUM_1
#define TJC_BAUD_RATE      115200
#define TX_BUF_SIZE        256

// 表情指令字符串映射表（下标与 EmotionType 枚举值对应）
static const char* EMOTION_COMMANDS[] = {
    [EMOTION_SMILE]     = "page page1\xff\xff\xff",
    [EMOTION_SAD]       = "page page2\xff\xff\xff",
    [EMOTION_SURPRISED] = "page page3\xff\xff\xff",
    [EMOTION_SCARED]    = "page page4\xff\xff\xff",
    [EMOTION_ANGRY]     = "page page5\xff\xff\xff",
    [EMOTION_LOVE]      = "page page6\xff\xff\xff",
    [EMOTION_THINK]     = "page page7\xff\xff\xff",
    [EMOTION_BYE]       = "page page8\xff\xff\xff"
};

// 清屏指令
#define CMD_CLEAR_SCREEN  "cls\xff\xff\xff"

TjcDisplayController::TjcDisplayController(gpio_num_t tx_pin, gpio_num_t rx_pin)
    : is_initialized_(false)
    , uart_num_(TJC_UART_PORT)
    , tx_pin_(tx_pin)
    , rx_pin_(rx_pin) {
}

TjcDisplayController::~TjcDisplayController() {
    if (is_initialized_) {
        uart_driver_delete(uart_num_);
    }
}

bool TjcDisplayController::Initialize() {
    if (is_initialized_) return true;

    ESP_LOGI(TAG, "初始化 TJC 串口屏 (UART%d, TX:%d, RX:%d, baud:%d)",
             uart_num_, tx_pin_, rx_pin_, TJC_BAUD_RATE);

    uart_config_t uart_config = {
        .baud_rate = TJC_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_param_config(uart_num_, &uart_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config failed: %s", esp_err_to_name(err));
        return false;
    }

    err = uart_set_pin(uart_num_, tx_pin_, rx_pin_, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin failed: %s", esp_err_to_name(err));
        return false;
    }

    err = uart_driver_install(uart_num_, TX_BUF_SIZE, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install failed: %s", esp_err_to_name(err));
        return false;
    }

    is_initialized_ = true;
    ESP_LOGI(TAG, "TJC 串口屏初始化成功");

    return true;
}

void TjcDisplayController::SendString(const char* str) {
    if (!is_initialized_ || str == nullptr) return;

    size_t len = strlen(str);
    int written = uart_write_bytes(uart_num_, str, len);
    if (written != len) {
        ESP_LOGW(TAG, "发送字符串失败: 只发送了 %d/%d 字节", written, len);
    } else {
        ESP_LOGD(TAG, "发送字符串 (%zu 字节): %.*s", len, (int)len, str);
    }
}

void TjcDisplayController::ShowEmotion(EmotionType emotion) {
    if (emotion < 0 || emotion > EMOTION_BYE) {
        ESP_LOGE(TAG, "无效的表情 ID: %d", emotion);
        return;
    }
    const char* cmd = EMOTION_COMMANDS[emotion];
    if (cmd == nullptr) {
        ESP_LOGE(TAG, "表情 ID %d 对应的指令字符串为空", emotion);
        return;
    }
    ESP_LOGI(TAG, "显示表情 ID=%d", emotion);
    SendString(cmd);
}

void TjcDisplayController::ClearScreen() {
    ESP_LOGI(TAG, "清屏");
    SendString(CMD_CLEAR_SCREEN);
}

void TjcDisplayController::InitializeTools() {
    auto& mcp_server = McpServer::GetInstance();

    ESP_LOGI(TAG, "注册 TJC 串口屏 MCP 工具...");

    mcp_server.AddTool("self.display.show_emotion",
                       "在串口屏上显示表情。emotion参数可选值: smile(笑脸), sad(悲伤), angry(生气), surprised(惊讶), scared(害怕), love(爱心), think(思考), bye(再见)",
                       PropertyList({Property("emotion", kPropertyTypeString, "smile")}),
                       [this](const PropertyList& properties) -> ReturnValue {
                           std::string emotion = properties["emotion"].value<std::string>();
                           std::string result;
                           
                           if (emotion == "smile") {
                               ShowSmile();
                               result = "已显示笑脸";
                           } else if (emotion == "sad") {
                               ShowSad();
                               result = "已显示悲伤表情";
                           } else if (emotion == "angry") {
                               ShowAngry();
                               result = "已显示生气表情";
                           } else if (emotion == "surprised") {
                               ShowSurprised();
                               result = "已显示惊讶表情";
                           } else if (emotion == "scared") {
                               ShowScared();
                               result = "已显示害怕表情";
                           } else if (emotion == "love") {
                               ShowLove();
                               result = "已显示爱心表情";
                           } else if (emotion == "think") {
                               ShowThink();
                               result = "已显示思考表情";
                           } else if (emotion == "bye") {
                               ShowBye();
                               result = "已显示再见表情";
                           } else {
                               return "无效的表情类型，可选值: smile, sad, angry, surprised, scared, love, think, bye";
                           }
                           
                           return result;
                       });

    mcp_server.AddTool("self.display.clear",
                       "清空串口屏显示",
                       PropertyList(),
                       [this](const PropertyList&) -> ReturnValue {
                           ClearScreen();
                           return "屏幕已清空";
                       });

    ESP_LOGI(TAG, "TJC 串口屏 MCP 工具注册完成");
}