#ifndef INMP441_FFT_H
#define INMP441_FFT_H

#include <stdbool.h>

#include "esp_err.h"

esp_err_t inmp441_init(void);
esp_err_t inmp441_get_latest(float *frequency_hz, float *level_dbfs, bool *has_frequency);
esp_err_t inmp441_adc_quiet_begin(void);
esp_err_t inmp441_adc_quiet_end(void);

#endif
