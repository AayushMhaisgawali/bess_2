#ifndef PT1000_MAX31865_H
#define PT1000_MAX31865_H

#include <stdint.h>
#include "esp_err.h"

typedef struct {
    int miso_io;
    int mosi_io;
    int sclk_io;
    int cs_io;
} pt1000_max31865_config_t;

esp_err_t pt1000_max31865_init(const pt1000_max31865_config_t *config);
esp_err_t pt1000_max31865_read_temperature(float *temperature_c);

#endif
