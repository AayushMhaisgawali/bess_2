#ifndef ADC_SHARED_H
#define ADC_SHARED_H

#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"

esp_err_t adc2_shared_get_handle(adc_oneshot_unit_handle_t *out_handle);

#endif
