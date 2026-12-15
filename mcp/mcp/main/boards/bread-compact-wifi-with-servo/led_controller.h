// #ifndef __LED_CONTROLLER_H__
// #define __LED_CONTROLLER_H__

// #include "driver/gpio.h"
// #include "esp_log.h"
// #include "freertos/FreeRTOS.h"
// #include "freertos/task.h"
// #include "config.h"

// class LedController {
// public:
//     LedController();
//     ~LedController();

//     // 初始化LED
//     bool Initialize();

//     // 基础控制方法
//     void TurnOn();    // 开灯
//     void TurnOff();   // 关灯
//     void Toggle();    // 翻转状态

//     // 状态查询
//     bool IsOn() const { return is_on_; }

//     // MCP工具注册
//     void InitializeTools();

// private:
//     bool is_initialized_;
//     bool is_on_;
// };

// #endif // __LED_CONTROLLER_H__