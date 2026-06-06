#include "voltage_sensor.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "adc_shared.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define ADC_UNIT_USED              ADC_UNIT_2
#define ADC_CHANNEL_USED           ADC_CHANNEL_3
#define ADC_ATTEN_USED             ADC_ATTEN_DB_12
#define ADC_BITWIDTH_USED          ADC_BITWIDTH_DEFAULT

#define DIVIDER_R1_OHMS            220000.0f
#define DIVIDER_R2_OHMS            10000.0f

#define ADC_FALLBACK_FULL_SCALE_MV 3300.0f

#define ADC_SAMPLES_PER_READING    64
#define SAMPLE_DELAY_MS            2

#define ADC_ZERO_RAW_THRESHOLD     4

#define USER_CALIBRATION_FACTOR    1.0000f

static const char *TAG = "battery_voltage";

static const float DIVIDER_SCALE =
    ((DIVIDER_R1_OHMS + DIVIDER_R2_OHMS) / DIVIDER_R2_OHMS);

static adc_oneshot_unit_handle_t s_adc_handle = NULL;
static adc_cali_handle_t s_cali_handle = NULL;
static bool s_calibration_enabled = false;
static bool s_voltage_sensor_initialized = false;

static bool adc_calibration_init(adc_cali_handle_t *out_handle)
{
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED

    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_USED,
        .chan = ADC_CHANNEL_USED,
        .atten = ADC_ATTEN_USED,
        .bitwidth = ADC_BITWIDTH_USED,
    };

    if (adc_cali_create_scheme_curve_fitting(&cali_config, out_handle) == ESP_OK) {
        ESP_LOGI(TAG, "ADC calibration: curve fitting");
        return true;
    }

#endif

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED

    adc_cali_line_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_USED,
        .atten = ADC_ATTEN_USED,
        .bitwidth = ADC_BITWIDTH_USED,
    };

    if (adc_cali_create_scheme_line_fitting(&cali_config, out_handle) == ESP_OK) {
        ESP_LOGI(TAG, "ADC calibration: line fitting");
        return true;
    }

#endif

    ESP_LOGW(TAG, "ADC calibration unavailable");
    *out_handle = NULL;

    return false;
}

static int read_average_raw(adc_oneshot_unit_handle_t adc_handle)
{
    int32_t raw_sum = 0;

    for (int i = 0; i < ADC_SAMPLES_PER_READING; i++) {
        int raw = 0;

        ESP_ERROR_CHECK(
            adc_oneshot_read(adc_handle, ADC_CHANNEL_USED, &raw)
        );

        raw_sum += raw;

        vTaskDelay(pdMS_TO_TICKS(SAMPLE_DELAY_MS));
    }

    return (int)(raw_sum / ADC_SAMPLES_PER_READING);
}

static float raw_to_adc_voltage(
    int raw_value,
    bool calibration_enabled,
    adc_cali_handle_t cali_handle)
{
    if (raw_value <= ADC_ZERO_RAW_THRESHOLD) {
        return 0.0f;
    }

    if (calibration_enabled) {
        int voltage_mv = 0;

        ESP_ERROR_CHECK(
            adc_cali_raw_to_voltage(
                cali_handle,
                raw_value,
                &voltage_mv
            )
        );

        return voltage_mv / 1000.0f;
    }

    return ((float)raw_value / 4095.0f) *
           (ADC_FALLBACK_FULL_SCALE_MV / 1000.0f);
}

static float adc_to_battery_voltage(float adc_voltage)
{
    return adc_voltage *
           DIVIDER_SCALE *
           USER_CALIBRATION_FACTOR;
}

esp_err_t voltage_sensor_init(void)
{
    ESP_RETURN_ON_ERROR(
        adc2_shared_get_handle(&s_adc_handle),
        TAG,
        "failed to get shared ADC2 unit"
    );

    adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN_USED,
        .bitwidth = ADC_BITWIDTH_USED,
    };

    ESP_RETURN_ON_ERROR(
        adc_oneshot_config_channel(
            s_adc_handle,
            ADC_CHANNEL_USED,
            &channel_config
        ),
        TAG,
        "failed to configure ADC channel"
    );

    s_calibration_enabled = adc_calibration_init(&s_cali_handle);

    ESP_LOGI(TAG, "GPIO14 ADC ready");
    ESP_LOGI(TAG, "Voltage divider scale: %.4f", DIVIDER_SCALE);

    s_voltage_sensor_initialized = true;
    return ESP_OK;
}

esp_err_t voltage_sensor_read(float *battery_voltage, float *adc_voltage, int *raw_average)
{
    if (battery_voltage == NULL || adc_voltage == NULL || raw_average == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_voltage_sensor_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    *raw_average = read_average_raw(s_adc_handle);
    *adc_voltage = raw_to_adc_voltage(
        *raw_average,
        s_calibration_enabled,
        s_cali_handle
    );
    *battery_voltage = adc_to_battery_voltage(*adc_voltage);

    return ESP_OK;
}
