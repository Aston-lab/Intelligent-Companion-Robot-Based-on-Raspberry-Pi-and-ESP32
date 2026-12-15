#pragma once

#include <stdint.h>

#include "config.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rom/ets_sys.h"

#define DHT11_PIN              CARE_DHT11_GPIO
#define DHT11_Dout_LOW()       gpio_set_level(DHT11_PIN, 0)
#define DHT11_Dout_HIGH()      gpio_set_level(DHT11_PIN, 1)
#define DHT11_Data_IN()        gpio_get_level(DHT11_PIN)

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t humi_high8bit;
    uint8_t humi_low8bit;
    uint8_t temp_high8bit;
    uint8_t temp_low8bit;
    uint8_t check_sum;
    float humidity;
    float temperature;
} DHT11_Data_TypeDef;

void DHT11_Init(void);
uint8_t DHT11_Read_TempAndHumidity(DHT11_Data_TypeDef *data);

#define SUCCESS 1
#define ERROR   0

#ifdef __cplusplus
}
#endif
