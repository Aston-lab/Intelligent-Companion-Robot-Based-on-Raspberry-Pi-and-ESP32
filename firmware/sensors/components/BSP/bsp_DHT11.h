#ifndef __BSP_DHT11_H__
#define __BSP_DHT11_H__

#include "driver/gpio.h"
#include "rom/ets_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// 引脚定义
#define DHT11_PIN              GPIO_NUM_5

// 总线操作宏
#define DHT11_Dout_LOW()       gpio_set_level(DHT11_PIN, 0)
#define DHT11_Dout_HIGH()      gpio_set_level(DHT11_PIN, 1)
#define DHT11_Data_IN()        gpio_get_level(DHT11_PIN)

// 数据结构体
typedef struct
{
    uint8_t  humi_high8bit;
    uint8_t  humi_low8bit;
    uint8_t  temp_high8bit;
    uint8_t  temp_low8bit;
    uint8_t  check_sum;
    float    humidity;
    float    temperature;
} DHT11_Data_TypeDef;

// 函数声明
void DHT11_Init(void);
uint8_t DHT11_Read_TempAndHumidity(DHT11_Data_TypeDef *DHT11_Data);

#define SUCCESS  1
#define ERROR    0

#endif
