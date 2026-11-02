#include "tcrt5000_sensor.h"

#include <stdbool.h>
#include <stdio.h>

#include "i2cdev.h"
#include "mcp23x17.h"

#define TCRT_I2C_PORT I2C_NUM_1
#define TCRT_I2C_SDA_GPIO GPIO_NUM_17
#define TCRT_I2C_SCL_GPIO GPIO_NUM_18
#define TCRT_MCP23017_ADDRESS MCP23X17_ADDR_BASE
#define TCRT_INPUT_MASK 0x00FFu
#define MCP_ALL_INPUT_MASK 0xFFFFu

static mcp23x17_t s_tcrt_expander;
static bool s_tcrt_initialized;

esp_err_t TCRT5000_init(void)
{
    if (s_tcrt_initialized) {
        return ESP_OK;
    }

    esp_err_t ret = i2cdev_init();
    if (ret != ESP_OK) {
        return ret;
    }

    ret = mcp23x17_init_desc(&s_tcrt_expander,
                             TCRT_MCP23017_ADDRESS,
                             TCRT_I2C_PORT,
                             TCRT_I2C_SDA_GPIO,
                             TCRT_I2C_SCL_GPIO);
    if (ret != ESP_OK) {
        return ret;
    }

    s_tcrt_expander.cfg.sda_pullup_en = 1;
    s_tcrt_expander.cfg.scl_pullup_en = 1;

    // Configure GPA0-GPA7 as inputs for the eight TCRT5000 digital outputs.
    ret = mcp23x17_port_set_mode(&s_tcrt_expander, MCP_ALL_INPUT_MASK);
    if (ret != ESP_OK) {
        return ret;
    }

    // Enable pull-ups only on the eight connected inputs.
    ret = mcp23x17_port_set_pullup(&s_tcrt_expander, TCRT_INPUT_MASK);
    if (ret != ESP_OK) {
        return ret;
    }

    s_tcrt_initialized = true;
    return ESP_OK;
}

void TCRT5000_read_all(void)
{
    uint8_t values[TCRT5000_NUM_SENSORS] = {0};
    if (TCRT5000_read_values(values) != ESP_OK) {
        printf("TCRT5000: read failed\n");
        return;
    }

    printf("TCRT5000:");
    for (int i = 0; i < TCRT5000_NUM_SENSORS; i++) {
        printf(" %u", (unsigned)values[i]);
    }
    printf("\n");
}

esp_err_t TCRT5000_read_values(uint8_t values[TCRT5000_NUM_SENSORS])
{
    if (values == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_tcrt_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    uint16_t pin_levels = 0;
    esp_err_t ret = mcp23x17_port_read(&s_tcrt_expander, &pin_levels);
    if (ret != ESP_OK) {
        return ret;
    }

    for (int i = 0; i < TCRT5000_NUM_SENSORS; i++) {
        values[i] = (uint8_t)((pin_levels >> i) & 0x01u);
    }
    return ESP_OK;
}
