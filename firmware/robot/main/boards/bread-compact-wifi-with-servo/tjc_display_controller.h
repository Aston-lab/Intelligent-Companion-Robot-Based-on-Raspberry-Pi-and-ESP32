#ifndef __TJC_DISPLAY_CONTROLLER_H__
#define __TJC_DISPLAY_CONTROLLER_H__

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mcp_server.h"
#include "config.h"

// 表情 ID 定义（数字枚举，仅用于内部逻辑）
enum EmotionType {
    EMOTION_SMILE = 0,      // 笑脸
    EMOTION_SAD = 1,        // 悲伤
    EMOTION_SURPRISED = 2,  // 惊讶
    EMOTION_SCARED = 3,     // 害怕
    EMOTION_ANGRY = 4,      // 生气
    EMOTION_LOVE = 5,       // 爱心
    EMOTION_THINK = 6,      // 思考
    EMOTION_BYE = 7,        // 再见
};

class TjcDisplayController {
public:
    TjcDisplayController(gpio_num_t tx_pin, gpio_num_t rx_pin);
    ~TjcDisplayController();

    bool Initialize();                      // 初始化串口
    void ShowEmotion(EmotionType emotion);  // 显示表情（发送字符串指令）
    void ShowSmile()   { ShowEmotion(EMOTION_SMILE); }
    void ShowSad()     { ShowEmotion(EMOTION_SAD); }
    void ShowSurprised(){ ShowEmotion(EMOTION_SURPRISED); }
    void ShowScared()  { ShowEmotion(EMOTION_SCARED); }
    void ShowAngry()   { ShowEmotion(EMOTION_ANGRY); }
    void ShowThink()   { ShowEmotion(EMOTION_THINK); }
    void ShowBye()     { ShowEmotion(EMOTION_BYE); }
    void ShowLove()    { ShowEmotion(EMOTION_LOVE); }

    void ClearScreen();                     // 清屏（发送清屏指令）
    void InitializeTools();                 // 注册 MCP 工具

private:
    bool is_initialized_;
    uart_port_t uart_num_;
    gpio_num_t tx_pin_;
    gpio_num_t rx_pin_;

    // 直接发送原始字符串（不含结尾的 '\0'，但会发送字符串中的所有字节，包括其中的 \xff）
    void SendString(const char* str);
};

#endif // __TJC_DISPLAY_CONTROLLER_H__