#include "tcrt5000_sensor.h"

#include <stdio.h>

#include "driver/gpio.h"

static const gpio_num_t sensors[TCRT5000_NUM_SENSORS] = {
    GPIO_NUM_17,
    GPIO_NUM_3,
    GPIO_NUM_18,
    GPIO_NUM_5,
    GPIO_NUM_6,
    GPIO_NUM_7,
    GPIO_NUM_15,
    GPIO_NUM_16
};

esp_err_t TCRT5000_init(void)
{
    for (int i = 0; i < TCRT5000_NUM_SENSORS; i++) {
        gpio_config_t io_conf = {
            .pin_bit_mask = (1ULL << sensors[i]),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };

        esp_err_t ret = gpio_config(&io_conf);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    return ESP_OK;
}

void TCRT5000_read_all(void)
{
    printf("TCRT5000: ");

    for (int i = 0; i < TCRT5000_NUM_SENSORS; i++) {
        int val = gpio_get_level(sensors[i]);
        printf("%d ", val);
    }

    printf("\n");
}

esp_err_t TCRT5000_read_values(uint8_t values[TCRT5000_NUM_SENSORS])
{
    if (values == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    for (int i = 0; i < TCRT5000_NUM_SENSORS; i++) {
        values[i] = (uint8_t)gpio_get_level(sensors[i]);
    }

    return ESP_OK;
}
