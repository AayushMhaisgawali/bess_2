#ifndef DS18B20_SENSOR_H
#define DS18B20_SENSOR_H

#include <stdint.h>

#include "esp_err.h"

#define DS18B20_SENSOR_MAX_DEVICES 8

esp_err_t ds18b20_sensor_init(void);
esp_err_t ds18b20_sensor_read_all(float temperatures[DS18B20_SENSOR_MAX_DEVICES], int *sensor_count);

#endif
