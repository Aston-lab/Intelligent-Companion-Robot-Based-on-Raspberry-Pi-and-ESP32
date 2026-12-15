#ifndef __BSP_BATTERY_H__
#define __BSP_BATTERY_H__

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float voltage_v;
    float current_ma;
    float used_mah;
    float remaining_pct;
    float internal_resistance_ohm;
    bool charging;
} battery_data_t;

esp_err_t BatteryMonitor_Init(void);
esp_err_t BatteryMonitor_Update(battery_data_t *out_data);

#ifdef __cplusplus
}
#endif

#endif
