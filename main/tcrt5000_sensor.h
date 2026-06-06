#ifndef TCRT5000_SENSOR_H
#define TCRT5000_SENSOR_H

#include <stdint.h>
#include "esp_err.h"

#define TCRT5000_NUM_SENSORS 8

esp_err_t TCRT5000_init(void);
void TCRT5000_read_all(void);
esp_err_t TCRT5000_read_values(uint8_t values[TCRT5000_NUM_SENSORS]);

#endif
