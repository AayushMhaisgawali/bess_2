#ifndef CURRENT_SENSOR_H
#define CURRENT_SENSOR_H

#include "esp_err.h"

esp_err_t current_sensor_init(void);
esp_err_t current_sensor_read(float *raw_voltage, float *corrected_voltage, float *current_a);

#endif
