#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

// Pinos I2C do VL53L0X
#define TOF_I2C_SDA_GPIO        GPIO_NUM_11
#define TOF_I2C_SCL_GPIO        GPIO_NUM_12
#define TOF_I2C_PORT            I2C_NUM_0

// Opcional: defina um GPIO livre (ex: GPIO_NUM_10) se ligar o pino XSHUT do sensor na ESP32-S3
#define TOF_XSHUT_GPIO          GPIO_NUM_NC

#define TOF_DEFAULT_MIN_DIST_MM 65
#define TOF_DEFAULT_MAX_DIST_MM 200
#define TOF_CONFIRM_SAMPLES     3

typedef struct {
    bool     found;
    float    angle_deg;
    uint16_t distance_mm;
} tof_target_t;

esp_err_t tof_scanner_init(void);
void tof_scanner_set_range_mm(uint16_t min_mm, uint16_t max_mm);
void tof_scanner_get_range_mm(uint16_t *min_mm, uint16_t *max_mm);
void tof_scanner_reset_target(void);
bool tof_scanner_poll_at_angle(float current_angle_deg);
tof_target_t tof_scanner_get_target(void);
uint16_t tof_scanner_get_last_distance_mm(void);

#ifdef __cplusplus
}
#endif