#ifndef SHT30_SENSOR_H
#define SHT30_SENSOR_H

#include "esp_err.h"

typedef struct {
    int i2c_port;
    int sda_gpio;
    int scl_gpio;
} sht30_sensor_config_t;

esp_err_t sht30_sensor_init(const sht30_sensor_config_t *config);
esp_err_t sht30_sensor_read(float *temperature, float *humidity);

#endif
