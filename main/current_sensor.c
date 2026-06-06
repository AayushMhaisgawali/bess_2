#include "current_sensor.h"

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#include "esp_check.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"

#define CURRENT_ADC_UNIT      ADC_UNIT_1
#define CURRENT_ADC_CHANNEL   ADC_CHANNEL_3
#define CURRENT_ADC_ATTEN     ADC_ATTEN_DB_12
#define CURRENT_ADC_BITWIDTH  ADC_BITWIDTH_DEFAULT

#define CURRENT_SENSOR_SAMPLES         6000
#define CURRENT_SENSOR_VOLTS_PER_AMP   0.01547f
#define CURRENT_SENSOR_SIGN            1.0f
#define CURRENT_SENSOR_ZERO_DEADBAND_A 0.60f
#define CURRENT_ADC_FALLBACK_MV        3300

static adc_oneshot_unit_handle_t s_adc_handle = NULL;
static adc_cali_handle_t s_cali_handle = NULL;
static bool s_initialized = false;
static bool s_calibration_enabled = false;
static float s_zero_voltage = 0.0f;

static bool current_sensor_cali_init(adc_cali_handle_t *out_handle)
{
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = CURRENT_ADC_UNIT,
        .chan = CURRENT_ADC_CHANNEL,
        .atten = CURRENT_ADC_ATTEN,
        .bitwidth = CURRENT_ADC_BITWIDTH,
    };

    if (adc_cali_create_scheme_curve_fitting(&cali_config, out_handle) == ESP_OK) {
        return true;
    }
#endif

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t cali_config = {
        .unit_id = CURRENT_ADC_UNIT,
        .atten = CURRENT_ADC_ATTEN,
        .bitwidth = CURRENT_ADC_BITWIDTH,
    };

    if (adc_cali_create_scheme_line_fitting(&cali_config, out_handle) == ESP_OK) {
        return true;
    }
#endif

    *out_handle = NULL;
    return false;
}

static float current_sensor_read_voltage_avg(void)
{
    int64_t voltage_sum_mv = 0;
    int valid_samples = 0;

    for (int i = 0; i < CURRENT_SENSOR_SAMPLES; i++) {
        int raw = 0;
        if (adc_oneshot_read(s_adc_handle, CURRENT_ADC_CHANNEL, &raw) == ESP_OK) {
            int voltage_mv = 0;

            if (s_calibration_enabled) {
                ESP_ERROR_CHECK(adc_cali_raw_to_voltage(s_cali_handle, raw, &voltage_mv));
            } else {
                voltage_mv = (raw * CURRENT_ADC_FALLBACK_MV) / 4095;
            }

            voltage_sum_mv += voltage_mv;
            valid_samples++;
        }
    }

    if (valid_samples == 0) {
        return 0.0f;
    }

    return (voltage_sum_mv / (float)valid_samples) / 1000.0f;
}

esp_err_t current_sensor_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = CURRENT_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_RETURN_ON_ERROR(
        adc_oneshot_new_unit(&unit_config, &s_adc_handle),
        "CURRENT_SENSOR",
        "failed to initialize ADC1 unit"
    );

    adc_oneshot_chan_cfg_t channel_config = {
        .atten = CURRENT_ADC_ATTEN,
        .bitwidth = CURRENT_ADC_BITWIDTH,
    };
    ESP_RETURN_ON_ERROR(
        adc_oneshot_config_channel(s_adc_handle, CURRENT_ADC_CHANNEL, &channel_config),
        "CURRENT_SENSOR",
        "failed to configure ADC channel"
    );

    s_calibration_enabled = current_sensor_cali_init(&s_cali_handle);
    s_zero_voltage = current_sensor_read_voltage_avg();
    s_initialized = true;
    return ESP_OK;
}

esp_err_t current_sensor_read(float *raw_voltage, float *corrected_voltage, float *current_a)
{
    if (raw_voltage == NULL || corrected_voltage == NULL || current_a == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    float voltage = current_sensor_read_voltage_avg();
    float delta_voltage = voltage - s_zero_voltage;
    float current = CURRENT_SENSOR_SIGN * (delta_voltage / CURRENT_SENSOR_VOLTS_PER_AMP);

    if (fabsf(current) < CURRENT_SENSOR_ZERO_DEADBAND_A) {
        current = 0.0f;
    }

    *raw_voltage = voltage;
    *corrected_voltage = delta_voltage;
    *current_a = current;

    return ESP_OK;
}
