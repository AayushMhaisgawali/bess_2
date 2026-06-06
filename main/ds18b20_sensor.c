#include "ds18b20_sensor.h"

#include "ds18b20.h"
#include "esp_check.h"
#include "esp_log.h"
#include "onewire_bus.h"

#define ONEWIRE_GPIO        47
#define MAX_DS18B20_DEVICES DS18B20_SENSOR_MAX_DEVICES
#define SENSOR_RESOLUTION   DS18B20_RESOLUTION_11B

static const char *TAG = "DS18B20_MULTI";

static onewire_bus_handle_t s_bus = NULL;
static ds18b20_device_handle_t s_sensors[MAX_DS18B20_DEVICES];
static int s_sensor_count = 0;

esp_err_t ds18b20_sensor_init(void)
{
    onewire_bus_config_t bus_config = {
        .bus_gpio_num = ONEWIRE_GPIO,
        .flags = {
            .en_pull_up = true,
        }
    };

    onewire_bus_rmt_config_t rmt_config = {
        .max_rx_bytes = 10,
    };

    ESP_RETURN_ON_ERROR(onewire_new_bus_rmt(&bus_config, &rmt_config, &s_bus), TAG, "failed to create 1-Wire bus");

    onewire_device_iter_handle_t iter = NULL;
    onewire_device_t device;
    esp_err_t res;

    ESP_RETURN_ON_ERROR(onewire_new_device_iter(s_bus, &iter), TAG, "failed to create 1-Wire device iterator");
    ESP_LOGI(TAG, "Searching for DS18B20 sensors...");

    while ((res = onewire_device_iter_get_next(iter, &device)) == ESP_OK) {
        ds18b20_config_t cfg = { 0 };

        if (s_sensor_count < MAX_DS18B20_DEVICES &&
            ds18b20_new_device_from_enumeration(&device, &cfg, &s_sensors[s_sensor_count]) == ESP_OK) {
            ESP_ERROR_CHECK(ds18b20_set_resolution(s_sensors[s_sensor_count], SENSOR_RESOLUTION));
            ESP_LOGI(TAG, "Found sensor %d, address: %016llX", s_sensor_count, device.address);
            s_sensor_count++;
        }
    }

    onewire_del_device_iter(iter);

    ESP_LOGI(TAG, "Total sensors found: %d", s_sensor_count);

    return ESP_OK;
}

esp_err_t ds18b20_sensor_read_all(float temperatures[DS18B20_SENSOR_MAX_DEVICES], int *sensor_count)
{
    if (temperatures == NULL || sensor_count == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    *sensor_count = s_sensor_count;

    ESP_RETURN_ON_ERROR(
        ds18b20_trigger_temperature_conversion_for_all(s_bus),
        TAG,
        "failed to trigger temperature conversion"
    );

    for (int i = 0; i < s_sensor_count; i++) {
        ESP_RETURN_ON_ERROR(
            ds18b20_get_temperature(s_sensors[i], &temperatures[i]),
            TAG,
            "failed to read temperature"
        );
    }

    return ESP_OK;
}
