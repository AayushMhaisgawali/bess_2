#include "adc_shared.h"

#include "esp_check.h"

static adc_oneshot_unit_handle_t s_adc2_handle = NULL;

esp_err_t adc2_shared_get_handle(adc_oneshot_unit_handle_t *out_handle)
{
    if (out_handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_adc2_handle == NULL) {
        adc_oneshot_unit_init_cfg_t unit_config = {
            .unit_id = ADC_UNIT_2,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };

        ESP_RETURN_ON_ERROR(
            adc_oneshot_new_unit(&unit_config, &s_adc2_handle),
            "ADC_SHARED",
            "failed to initialize shared ADC2 unit"
        );
    }

    *out_handle = s_adc2_handle;
    return ESP_OK;
}
