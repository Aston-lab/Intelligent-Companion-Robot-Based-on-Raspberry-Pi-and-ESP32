#include "dht11_sensor.h"
#include "esp_log.h"
#include "freertos/portmacro.h"
#include <stdbool.h>

static const char *TAG = "BSP_DHT11";

static void DHT11_Mode_IPU(void);
static void DHT11_Mode_Out_PP(void);
static bool DHT11_WaitLevel(int level, uint32_t timeout_us);
static bool DHT11_ReadByte(uint8_t *byte);

#define Bit_RESET 0
#define Bit_SET   1

static void DHT11_Mode_IPU(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << DHT11_PIN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
}

static void DHT11_Mode_Out_PP(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << DHT11_PIN,
        .mode = GPIO_MODE_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
}

static bool DHT11_WaitLevel(int level, uint32_t timeout_us)
{
    while (timeout_us-- > 0) {
        if (DHT11_Data_IN() == level) {
            return true;
        }
        ets_delay_us(1);
    }
    return false;
}

static bool DHT11_ReadByte(uint8_t *byte)
{
    uint8_t temp = 0;

    for (uint8_t i = 0; i < 8; i++) {
        if (!DHT11_WaitLevel(Bit_SET, 70)) {
            return false;
        }

        ets_delay_us(40);

        if (DHT11_Data_IN() == Bit_SET) {
            if (!DHT11_WaitLevel(Bit_RESET, 80)) {
                return false;
            }
            temp |= (uint8_t)(0x01 << (7 - i));
        }
    }

    *byte = temp;
    return true;
}

void DHT11_Init(void)
{
    DHT11_Mode_Out_PP();
    DHT11_Dout_HIGH();
    ESP_LOGI(TAG, "DHT11 init done, data pin=GPIO%d", DHT11_PIN);
}

uint8_t DHT11_Read_TempAndHumidity(DHT11_Data_TypeDef *DHT11_Data)
{
    uint8_t temp;
    uint16_t humi_temp;
    const char *fail_reason = NULL;

    DHT11_Mode_Out_PP();
    DHT11_Dout_LOW();
    ets_delay_us(20000);

    DHT11_Dout_HIGH();
    ets_delay_us(30);

    DHT11_Mode_IPU();

    portDISABLE_INTERRUPTS();

    if (!DHT11_WaitLevel(Bit_RESET, 120)) {
        fail_reason = "no response low level";
        goto fail;
    }

    if (!DHT11_WaitLevel(Bit_SET, 120)) {
        fail_reason = "response low timeout";
        goto fail;
    }

    if (!DHT11_WaitLevel(Bit_RESET, 120)) {
        fail_reason = "response high timeout";
        goto fail;
    }

    if (!DHT11_ReadByte(&DHT11_Data->humi_high8bit) ||
        !DHT11_ReadByte(&DHT11_Data->humi_low8bit) ||
        !DHT11_ReadByte(&DHT11_Data->temp_high8bit) ||
        !DHT11_ReadByte(&DHT11_Data->temp_low8bit) ||
        !DHT11_ReadByte(&DHT11_Data->check_sum)) {
        fail_reason = "data bit timeout";
        goto fail;
    }

    portENABLE_INTERRUPTS();

    DHT11_Mode_Out_PP();
    DHT11_Dout_HIGH();

    humi_temp = DHT11_Data->humi_high8bit * 100 + DHT11_Data->humi_low8bit;
    DHT11_Data->humidity = (float)humi_temp / 100;

    humi_temp = DHT11_Data->temp_high8bit * 100 + DHT11_Data->temp_low8bit;
    DHT11_Data->temperature = (float)humi_temp / 100;

    temp = DHT11_Data->humi_high8bit + DHT11_Data->humi_low8bit +
           DHT11_Data->temp_high8bit + DHT11_Data->temp_low8bit;

    if (DHT11_Data->check_sum != temp) {
        ESP_LOGW(TAG,
                 "checksum failed: raw=%u,%u,%u,%u checksum=%u expected=%u",
                 DHT11_Data->humi_high8bit,
                 DHT11_Data->humi_low8bit,
                 DHT11_Data->temp_high8bit,
                 DHT11_Data->temp_low8bit,
                 DHT11_Data->check_sum,
                 temp);
        return ERROR;
    }

    return SUCCESS;

fail:
    portENABLE_INTERRUPTS();
    DHT11_Mode_Out_PP();
    DHT11_Dout_HIGH();
    ESP_LOGW(TAG, "read failed: %s, pin=GPIO%d level=%d", fail_reason, DHT11_PIN, DHT11_Data_IN());
    return ERROR;
}
