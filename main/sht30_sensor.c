#include "sht30_sensor.h"

#include <stdbool.h>

#include "esp_check.h"
#include "esp_err.h"
#include "i2cdev.h"
#include "sht3x.h"

static sht3x_t s_sht30_dev;
static bool s_sht30_initialized;

esp_err_t sht30_sensor_init(const sht30_sensor_config_t *config)
{
    if (config == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    i2cdev_init();

    s_sht30_dev = (sht3x_t){ 0 };
    // Use the ESP32-S3's weak internal pull-ups as a fallback; external
    // pull-ups on the SHT30 breakout are still recommended for a robust bus.
    s_sht30_dev.i2c_dev.cfg.sda_pullup_en = 1;
    s_sht30_dev.i2c_dev.cfg.scl_pullup_en = 1;

    ESP_RETURN_ON_ERROR(
        sht3x_init_desc(
            &s_sht30_dev,
            SHT3X_I2C_ADDR_GND,
            config->i2c_port,
            config->sda_gpio,
            config->scl_gpio
        ),
        "SHT30",
        "failed to initialize SHT30 descriptor"
    );
    ESP_RETURN_ON_ERROR(
        sht3x_init(&s_sht30_dev),
        "SHT30",
        "failed to initialize SHT30"
    );

    s_sht30_initialized = true;
    return ESP_OK;
}

esp_err_t sht30_sensor_read(float *temperature, float *humidity)
{
    if (temperature == NULL || humidity == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_sht30_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    return sht3x_measure(&s_sht30_dev, temperature, humidity);
}
