#include <stdbool.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "current_sensor.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "driver/uart.h"
#include "ds18b20_sensor.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "inmp441_fft.h"
#include "inverter_loss.h"
#include "inverter_thermal_model.h"
#include "lora_receiver.h"
#include "pt1000_max31865.h"
#include "sht30_sensor.h"
#include "tcrt5000_sensor.h"
#include "voltage_sensor.h"

#define PT1000_PIN_NUM_MISO 13
#define PT1000_PIN_NUM_MOSI 11
#define PT1000_PIN_NUM_CLK  12
#define PT1000_PIN_NUM_CS   10

#define SHT30_I2C_PORT 0
#define SHT30_SDA_GPIO 8
#define SHT30_SCL_GPIO 9

#define API_UART_PORT UART_NUM_1
#define API_UART_TX_GPIO 42
#define API_UART_BAUD 115200
#define API_UART_LINE_CAPACITY 4096

static char s_api_uart_line[API_UART_LINE_CAPACITY];

static void neopixel_force_off(void)
{
    rmt_tx_channel_config_t channel_config = {
        .gpio_num = GPIO_NUM_48,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10000000,
        .mem_block_symbols = 48,
        .trans_queue_depth = 1,
    };
    rmt_channel_handle_t channel = NULL;
    rmt_encoder_handle_t encoder = NULL;
    if (rmt_new_tx_channel(&channel_config, &channel) != ESP_OK) return;
    rmt_bytes_encoder_config_t encoder_config = {
        .bit0 = {.duration0 = 4, .level0 = 1, .duration1 = 9, .level1 = 0},
        .bit1 = {.duration0 = 8, .level0 = 1, .duration1 = 5, .level1 = 0},
        .flags.msb_first = 1,
    };
    if (rmt_new_bytes_encoder(&encoder_config, &encoder) == ESP_OK &&
        rmt_enable(channel) == ESP_OK) {
        const uint8_t off_rgb[3] = {0, 0, 0};
        rmt_transmit_config_t tx_config = {.loop_count = 0};
        if (rmt_transmit(channel, encoder, off_rgb, sizeof(off_rgb), &tx_config) == ESP_OK) {
            rmt_tx_wait_all_done(channel, 100);
        }
        rmt_disable(channel);
    }
    if (encoder) rmt_del_encoder(encoder);
    rmt_del_channel(channel);
    gpio_set_direction(GPIO_NUM_48, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_NUM_48, 0);
}

static const char *charger_label_for_sequence(uint8_t sequence)
{
    switch (sequence) {
    case 1:  return "pt1000_temp";
    case 2:  return "sht30_temp";
    case 3:  return "sht30_humidity";
    case 4:  return "mic_hz";
    case 5:  return "current";
    case 6:  return "current_raw";
    case 7:  return "power_est";
    case 8:  return "current_adc";
    case 9:  return "current_bias";
    case 10: return "current_adc_rms";
    case 11: return "current_signal_rms";
    case 12: return "p_loss";
    case 13: return "pred_temp";
    default: return "unknown";
    }
}

static const char *value_text(const char *packet_text)
{
    const char *separator = strchr(packet_text, ':');
    return separator != NULL ? separator + 1 : packet_text;
}

// Reverted to your safe switch-case to prevent buffer overflow issues
static const char *solar_label_for_sequence(uint8_t sequence)
{
    switch (sequence) {
    case 1:  return "solar_pv1";
    case 2:  return "solar_pv2";
    case 3:  return "solar_pv3";
    case 4:  return "solar_pv4";
    case 5:  return "solar_pv5";
    case 6:  return "solar_pv6";
    case 7:  return "solar_pv7";
    case 8:  return "solar_pv8";
    case 9:  return "solar_pv9";
    case 10: return "solar_pv10";
    case 11: return "solar_pv11";
    case 12: return "solar_pv12";
    default: return "solar_unknown";
    }
}

static bool snapshot_float_for_sequence(const lora_receiver_snapshot_t *snapshot, uint8_t sequence, float *value)
{
    if (snapshot == NULL || value == NULL || sequence < 1 || sequence > LORA_TOTAL_CHARGER_PACKETS) {
        return false;
    }

    const lora_labeled_entry_t *entry = &snapshot->entries[sequence - 1];
    if (!snapshot->has_data || !entry->present) {
        return false;
    }

    *value = strtof(value_text(entry->text), NULL);
    return true;
}

static void print_init_status(const char *name, esp_err_t ret)
{
    if (ret == ESP_OK) {
        printf("%-22s: OK\n", name);
    } else {
        printf("%-22s: FAILED (%s)\n", name, esp_err_to_name(ret));
    }
}

// Accepts the master snapshot so data doesn't tear
static void print_charger_radio_data(const lora_receiver_snapshot_t *snapshot)
{
    printf("\n================ CHARGER NRF24 DATA ================\n");

    if (!snapshot->has_data) {
        printf("%-22s: waiting/offline\n", "Status");
        printf("%-22s: %lu\n", "Packet Count", (unsigned long)snapshot->packet_count);
        printf("%-22s: %lu\n", "All RF Packets", (unsigned long)snapshot->total_rx_packets);
        printf("%-22s: 0x%02X\n", "Last RF Type", snapshot->last_packet_type);
        printf("%-22s: %lu\n", "Unknown RF Packets", (unsigned long)snapshot->unknown_packet_count);
        printf("%-22s: 0x%02X\n", "Radio STATUS", snapshot->radio_status);
        if (snapshot->packet_count > 0) {
            printf("%-22s: %lu ms\n", "Last Age", (unsigned long)snapshot->age_ms);
        } else {
            printf("%-22s: never\n", "Last Packet");
        }
        return;
    }

    printf("%-22s: receiving\n", "Status");
    printf("%-22s: %lu\n", "Packet Count", (unsigned long)snapshot->packet_count);
    printf("%-22s: %lu\n", "All RF Packets", (unsigned long)snapshot->total_rx_packets);
    printf("%-22s: %u\n", "Expected Set", snapshot->expected_packets);
    printf("%-22s: %lu ms\n", "Last Age", (unsigned long)snapshot->age_ms);

    for (int i = 0; i < LORA_TOTAL_CHARGER_PACKETS; i++) {
        if (snapshot->entries[i].present) {
            printf("%-22s: %s\n",
                   charger_label_for_sequence(snapshot->entries[i].sequence),
                   value_text(snapshot->entries[i].text));
        } else {
            printf("%-22s: --\n", charger_label_for_sequence((uint8_t)(i + 1)));
        }
    }
}

// Accepts the master snapshot so data doesn't tear
static void print_solar_radio_data(const lora_receiver_snapshot_t *snapshot)
{
    printf("\n================ SOLAR PV NRF24 DATA ================\n");

    if (snapshot->has_solar_environment) {
        printf("%-22s: %s\n", "Solar Environment", snapshot->solar_environment.text);
    } else {
        printf("%-22s: waiting/offline\n", "Solar Environment");
    }

    if (!snapshot->has_solar_pv) {
        printf("%-22s: waiting/offline\n", "Solar PV Status");
        printf("%-22s: %lu\n", "Solar Packets", (unsigned long)snapshot->solar_packet_count);
        if (snapshot->solar_packet_count > 0) {
            printf("%-22s: %lu ms\n", "Solar Last Age", (unsigned long)snapshot->solar_age_ms);
        } else {
            printf("%-22s: never\n", "Solar Last Packet");
        }
        return;
    }

    printf("%-22s: receiving\n", "Solar PV Status");
    printf("%-22s: %lu\n", "Solar Packets", (unsigned long)snapshot->solar_packet_count);
    printf("%-22s: %u\n", "Solar Expected Set", snapshot->solar_expected_packets);
    printf("%-22s: %lu ms\n", "Solar Last Age", (unsigned long)snapshot->solar_age_ms);
    printf("%-22s: %.2f C\n", "Solar Ambient Temp", snapshot->solar_ambient_temp_c);
    printf("%-22s: %.2f %%\n", "Solar Humidity", snapshot->solar_humidity_percent);
    printf("%-22s: %.2f W/m2\n", "Solar Irradiance", snapshot->solar_irradiance_wm2);
    printf("%-22s: %.2f W\n", "Solar P_out", snapshot->solar_p_out_w);

    for (int i = 0; i < LORA_TOTAL_SOLAR_PACKETS; i++) {
        if (snapshot->solar_entries[i].present) {
            if (snapshot->solar_panel_fault[i]) {
                printf("%-22s: FAULT\n", solar_label_for_sequence(snapshot->solar_entries[i].sequence));
            } else {
                printf("%-22s: T=%.2fC Pred=%.2fC dT=%.2fC Dust=%.2f%% P=%.1fW\n",
                       solar_label_for_sequence(snapshot->solar_entries[i].sequence),
                       snapshot->solar_measured_temp_c[i],
                       snapshot->solar_predicted_temp_c[i],
                       snapshot->solar_delta_temp_c[i],
                       snapshot->solar_dust_index_percent[i],
                       snapshot->solar_panel_power_w[i]);
            }
        } else {
            printf("%-22s: --\n", solar_label_for_sequence((uint8_t)(i + 1)));
        }
    }
}

static esp_err_t api_uart_init(void)
{
    const uart_config_t config = {
        .baud_rate = API_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t ret = uart_driver_install(API_UART_PORT, 2048, 0, 0, NULL, 0);
    if (ret != ESP_OK) return ret;
    ret = uart_param_config(API_UART_PORT, &config);
    if (ret != ESP_OK) return ret;
    return uart_set_pin(API_UART_PORT, API_UART_TX_GPIO, UART_PIN_NO_CHANGE,
                        UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

static bool json_append(size_t *used, const char *format, ...)
{
    if (*used >= sizeof(s_api_uart_line)) return false;
    va_list args;
    va_start(args, format);
    int written = vsnprintf(s_api_uart_line + *used,
                            sizeof(s_api_uart_line) - *used,
                            format, args);
    va_end(args);
    if (written < 0 || (size_t)written >= sizeof(s_api_uart_line) - *used) return false;
    *used += (size_t)written;
    return true;
}

static double json_number(float value)
{
    return isfinite(value) ? (double)value : 0.0;
}

static float charger_value_or_zero(const lora_receiver_snapshot_t *snapshot, uint8_t sequence)
{
    float value = 0.0f;
    (void)snapshot_float_for_sequence(snapshot, sequence, &value);
    return value;
}

static void send_api_telemetry(bool uart_ready,
                               bool has_current, float current_a, float current_adc_v, float current_delta_v,
                               bool has_voltage, float battery_voltage_v, float battery_adc_v, int battery_raw,
                               bool has_pt1000, float pt1000_c,
                               bool has_sht30, float sht30_c, float sht30_humidity,
                               bool has_mic, float mic_hz, float mic_dbfs,
                               bool has_tcrt, const uint8_t tcrt_values[TCRT5000_NUM_SENSORS],
                               bool has_ds18b20, const float ds18b20_values[DS18B20_SENSOR_MAX_DEVICES], int ds18b20_count,
                               const lora_receiver_snapshot_t *radio,
                               const inverter_loss_result_t *loss,
                               const inverter_thermal_result_t *thermal)
{
    if (!uart_ready || radio == NULL || loss == NULL || thermal == NULL) return;

    size_t used = 0;
    bool ok = json_append(&used,
        "{\"type\":\"bess_telemetry\",\"local\":{"
        "\"current\":{\"current_a\":%.4f,\"adc_voltage_v\":%.4f,\"delta_voltage_v\":%.4f},"
        "\"battery\":{\"voltage_v\":%.3f,\"adc_voltage_v\":%.4f,\"raw\":%d},"
        "\"pt1000\":{\"temperature_c\":%.3f,\"online\":%s},"
        "\"sht30\":{\"temperature_c\":%.3f,\"humidity_percent\":%.3f,\"online\":%s},"
        "\"mic\":{\"frequency_hz\":%.2f,\"level_dbfs\":%.2f,\"valid\":%s},"
        "\"tcrt5000\":{\"online\":%s,\"values\":[",
        json_number(current_a), json_number(current_adc_v), json_number(current_delta_v),
        json_number(battery_voltage_v), json_number(battery_adc_v), battery_raw,
        json_number(pt1000_c), has_pt1000 ? "true" : "false",
        json_number(sht30_c), json_number(sht30_humidity), has_sht30 ? "true" : "false",
        json_number(mic_hz), json_number(mic_dbfs), has_mic ? "true" : "false",
        has_tcrt ? "true" : "false");

    for (int i = 0; ok && i < TCRT5000_NUM_SENSORS; i++) {
        ok = json_append(&used, "%s%u", i ? "," : "", has_tcrt ? tcrt_values[i] : 0U);
    }
    ok = ok && json_append(&used, " ]},\"ds18b20\":{\"online\":%s,\"temperatures_c\":[",
                           has_ds18b20 ? "true" : "false");
    int ds_count = has_ds18b20 ? ds18b20_count : 0;
    if (ds_count < 0) ds_count = 0;
    if (ds_count > DS18B20_SENSOR_MAX_DEVICES) ds_count = DS18B20_SENSOR_MAX_DEVICES;
    for (int i = 0; ok && i < ds_count; i++) {
        ok = json_append(&used, "%s%.3f", i ? "," : "", json_number(ds18b20_values[i]));
    }
    ok = ok && json_append(&used,
        "]},\"battery_thermal\":{\"predicted_temperatures_c\":[]}},"
        "\"charger\":{\"online\":%s,\"values\":{"
        "\"pt1000_temp\":%.3f,\"sht30_temp\":%.3f,\"sht30_humidity\":%.3f,"
        "\"mic_hz\":%.2f,\"current\":%.4f,\"current_raw\":%.4f,"
        "\"power_est\":%.3f,\"current_adc\":%.4f,\"current_bias\":%.4f,"
        "\"current_adc_rms\":%.6f,\"current_signal_rms\":%.6f,"
        "\"p_loss\":%.3f,\"pred_temp\":%.3f}},",
        radio->has_data ? "true" : "false",
        json_number(charger_value_or_zero(radio, 1)), json_number(charger_value_or_zero(radio, 2)),
        json_number(charger_value_or_zero(radio, 3)), json_number(charger_value_or_zero(radio, 4)),
        json_number(charger_value_or_zero(radio, 5)), json_number(charger_value_or_zero(radio, 6)),
        json_number(charger_value_or_zero(radio, 7)), json_number(charger_value_or_zero(radio, 8)),
        json_number(charger_value_or_zero(radio, 9)), json_number(charger_value_or_zero(radio, 10)),
        json_number(charger_value_or_zero(radio, 11)), json_number(charger_value_or_zero(radio, 12)),
        json_number(charger_value_or_zero(radio, 13)));

    ok = ok && json_append(&used,
        "\"solar\":{\"online\":%s,\"ambient_temp_c\":%.3f,\"humidity_percent\":%.3f,"
        "\"irradiance_wm2\":%.3f,\"lux\":%.3f,\"panels\":[",
        radio->has_solar_pv ? "true" : "false",
        json_number(radio->solar_ambient_temp_c), json_number(radio->solar_humidity_percent),
        json_number(radio->solar_irradiance_wm2), json_number(radio->solar_irradiance_wm2 * 120.0f));
    bool first_panel = true;
    for (int i = 0; ok && i < LORA_TOTAL_SOLAR_PACKETS; i++) {
        if (!radio->solar_entries[i].present) continue;
        ok = json_append(&used,
            "%s{\"index\":%d,\"measured_temp_c\":%.3f,\"predicted_temp_c\":%.3f,"
            "\"dust_percent\":%.3f,\"power_w\":%.3f,\"fault\":%s}",
            first_panel ? "" : ",", i + 1,
            json_number(radio->solar_measured_temp_c[i]), json_number(radio->solar_predicted_temp_c[i]),
            json_number(radio->solar_dust_index_percent[i]), json_number(radio->solar_panel_power_w[i]),
            radio->solar_panel_fault[i] ? "true" : "false");
        first_panel = false;
    }
    ok = ok && json_append(&used,
        "]},\"inverter\":{\"mode\":\"%s\",\"battery_power_w\":%.3f,"
        "\"charger_power_w\":%.3f,\"solar_power_w\":%.3f,\"p_loss_w\":%.3f,"
        "\"predicted_temperature_c\":%.3f,\"real_temperature_c\":%.3f,\"thermal_ready\":%s}}\n",
        inverter_loss_mode_text(loss->mode), json_number(loss->battery_power_w),
        json_number(loss->charger_input_power_w), json_number(loss->solar_power_w),
        json_number(loss->p_loss_w), json_number(thermal->predicted_temperature_c),
        json_number(thermal->pt1000_temperature_c), thermal->prediction_ready ? "true" : "false");

    if (!ok) {
        ESP_LOGE("API_UART", "BESS telemetry JSON exceeded %u bytes; frame dropped",
                 (unsigned)sizeof(s_api_uart_line));
        return;
    }
    int written = uart_write_bytes(API_UART_PORT, s_api_uart_line, used);
    if (written != (int)used) {
        ESP_LOGW("API_UART", "UART write incomplete: %d/%u bytes", written, (unsigned)used);
    } else {
        ESP_LOGI("API_UART", "Sent BESS telemetry JSON (%u bytes)", (unsigned)used);
    }
}

void app_main(void)
{
    neopixel_force_off();

    printf("\n========================================\n");
    printf(" BESS LOCAL SENSORS + CHARGER/SOLAR LORA RX\n");
    printf("========================================\n");
    printf("LoRa RA-02: NSS GPIO6, RST GPIO45, DIO0 GPIO7, SCK GPIO39, MOSI GPIO40, MISO GPIO41\n");
    printf("LoRa: 433.92MHz, SF11/BW125/CR4-8, unchanged telemetry payload\n");
    printf("Keep current sensor at NO LOAD during startup zero calibration.\n\n");

    esp_err_t current_ret = current_sensor_init();
    print_init_status("BESS Current", current_ret);

    pt1000_max31865_config_t pt1000_config = {
        .miso_io = PT1000_PIN_NUM_MISO,
        .mosi_io = PT1000_PIN_NUM_MOSI,
        .sclk_io = PT1000_PIN_NUM_CLK,
        .cs_io = PT1000_PIN_NUM_CS,
    };
    esp_err_t pt1000_ret = pt1000_max31865_init(&pt1000_config);
    print_init_status("BESS PT1000", pt1000_ret);

    sht30_sensor_config_t sht30_config = {
        .i2c_port = SHT30_I2C_PORT,
        .sda_gpio = SHT30_SDA_GPIO,
        .scl_gpio = SHT30_SCL_GPIO,
    };
    esp_err_t sht30_ret = sht30_sensor_init(&sht30_config);
    print_init_status("BESS SHT30", sht30_ret);

    esp_err_t mic_ret = inmp441_init();
    print_init_status("BESS INMP441", mic_ret);

    esp_err_t tcrt_ret = TCRT5000_init();
    print_init_status("BESS TCRT5000", tcrt_ret);

    esp_err_t ds18b20_ret = ds18b20_sensor_init();
    print_init_status("BESS DS18B20", ds18b20_ret);

    esp_err_t voltage_ret = voltage_sensor_init();
    print_init_status("BESS Voltage", voltage_ret);

    esp_err_t lora_ret = lora_receiver_init();
    print_init_status("LoRa Charger/Solar RX", lora_ret);

    esp_err_t api_uart_ret = api_uart_init();
    bool api_uart_ready = (api_uart_ret == ESP_OK);
    print_init_status("API UART TX GPIO42", api_uart_ret);

    inverter_thermal_model_init();

    while (1) {
        bool has_bess_current = false;
        bool has_bess_voltage = false;
        bool has_bess_pt1000 = false;
        bool has_bess_sht30 = false;
        bool has_bess_mic = false;
        bool has_bess_tcrt = false;
        bool has_bess_ds18b20 = false;
        float bess_current_a = 0.0f;
        float bess_current_adc_v = 0.0f;
        float bess_current_delta_v = 0.0f;
        float bess_battery_voltage_v = 0.0f;
        float bess_battery_adc_v = 0.0f;
        int bess_battery_raw = 0;
        float bess_pt1000_temperature_c = 0.0f;
        float bess_sht30_temperature_c = 0.0f;
        float bess_sht30_humidity_percent = 0.0f;
        float bess_mic_frequency_hz = 0.0f;
        float bess_mic_level_dbfs = 0.0f;
        uint8_t tcrt_values[TCRT5000_NUM_SENSORS] = {0};
        float ds18b20_values[DS18B20_SENSOR_MAX_DEVICES] = {0};
        int ds18b20_count = 0;

        printf("\n================ BESS LOCAL SENSOR DATA ================\n");

        if (current_ret == ESP_OK) {
            float raw_voltage = 0.0f;
            float delta_voltage = 0.0f;
            float current_a = 0.0f;

            inmp441_adc_quiet_begin();
            esp_err_t ret = current_sensor_read(&raw_voltage, &delta_voltage, &current_a);
            inmp441_adc_quiet_end();

            if (ret == ESP_OK) {
                has_bess_current = true;
                bess_current_a = current_a;
                bess_current_adc_v = raw_voltage;
                bess_current_delta_v = delta_voltage;
                printf("%-22s: %.5f V\n", "BESS Current ADC", raw_voltage);
                printf("%-22s: %.5f V\n", "BESS Current Delta", delta_voltage);
                printf("%-22s: %.3f A\n", "BESS Current", current_a);
            } else {
                printf("%-22s: read failed (%s)\n", "BESS Current", esp_err_to_name(ret));
            }
        }

        if (pt1000_ret == ESP_OK) {
            float temperature_c = 0.0f;
            esp_err_t ret = pt1000_max31865_read_temperature(&temperature_c);
            if (ret == ESP_OK) {
                has_bess_pt1000 = true;
                bess_pt1000_temperature_c = temperature_c;
                printf("%-22s: %.2f C\n", "BESS PT1000 Temp", temperature_c);
            } else {
                printf("%-22s: read failed (%s)\n", "BESS PT1000", esp_err_to_name(ret));
            }
        }

        if (sht30_ret == ESP_OK) {
            float temperature_c = 0.0f;
            float humidity_percent = 0.0f;
            esp_err_t ret = sht30_sensor_read(&temperature_c, &humidity_percent);
            if (ret == ESP_OK) {
                has_bess_sht30 = true;
                bess_sht30_temperature_c = temperature_c;
                bess_sht30_humidity_percent = humidity_percent;
                printf("%-22s: %.2f C\n", "BESS SHT30 Temp", temperature_c);
                printf("%-22s: %.2f %%\n", "BESS SHT30 Humidity", humidity_percent);
            } else {
                printf("%-22s: read failed (%s)\n", "BESS SHT30", esp_err_to_name(ret));
            }
        }

        if (mic_ret == ESP_OK) {
            float frequency_hz = 0.0f;
            float level_dbfs = 0.0f;
            bool has_frequency = false;
            esp_err_t ret = inmp441_get_latest(&frequency_hz, &level_dbfs, &has_frequency);
            if (ret == ESP_OK) {
                has_bess_mic = has_frequency;
                bess_mic_frequency_hz = frequency_hz;
                bess_mic_level_dbfs = level_dbfs;
                printf("%-22s: %s\n", "BESS Mic Valid", has_frequency ? "yes" : "no");
                printf("%-22s: %.2f Hz\n", "BESS Mic Frequency", frequency_hz);
                printf("%-22s: %.2f dBFS\n", "BESS Mic Level", level_dbfs);
            } else {
                printf("%-22s: read failed (%s)\n", "BESS Mic", esp_err_to_name(ret));
            }
        }

        if (tcrt_ret == ESP_OK) {
            esp_err_t ret = TCRT5000_read_values(tcrt_values);
            if (ret == ESP_OK) {
                has_bess_tcrt = true;
                printf("%-22s:", "BESS TCRT5000");
                for (int i = 0; i < TCRT5000_NUM_SENSORS; i++) {
                    printf(" %u", tcrt_values[i]);
                }
                printf("\n");
            } else {
                printf("%-22s: read failed (%s)\n", "BESS TCRT5000", esp_err_to_name(ret));
            }
        }

        if (ds18b20_ret == ESP_OK) {
            esp_err_t ret = ds18b20_sensor_read_all(ds18b20_values, &ds18b20_count);
            if (ret == ESP_OK) {
                has_bess_ds18b20 = true;
                printf("%-22s: %d\n", "BESS DS18B20 Count", ds18b20_count);
                for (int i = 0; i < ds18b20_count && i < DS18B20_SENSOR_MAX_DEVICES; i++) {
                    printf("BESS DS18B20 Sensor[%d]: %.2f C\n", i, ds18b20_values[i]);
                }
            } else {
                printf("%-22s: read failed (%s)\n", "BESS DS18B20", esp_err_to_name(ret));
            }
        }

        if (voltage_ret == ESP_OK) {
            float battery_voltage = 0.0f;
            float adc_voltage = 0.0f;
            int raw_average = 0;
            esp_err_t ret = voltage_sensor_read(&battery_voltage, &adc_voltage, &raw_average);
            if (ret == ESP_OK) {
                has_bess_voltage = true;
                bess_battery_voltage_v = battery_voltage;
                bess_battery_adc_v = adc_voltage;
                bess_battery_raw = raw_average;
                printf("%-22s: %.2f V\n", "BESS Battery Voltage", battery_voltage);
                printf("%-22s: %.3f V\n", "BESS Battery ADC", adc_voltage);
                printf("%-22s: %d\n", "BESS Battery Raw", raw_average);
            } else {
                printf("%-22s: read failed (%s)\n", "BESS Voltage", esp_err_to_name(ret));
            }
        }

        // 1. One synchronized snapshot captures all packet data at this instant
        lora_receiver_snapshot_t radio_snapshot;
        esp_err_t radio_snap_ret = ESP_ERR_INVALID_STATE;

        if (lora_ret == ESP_OK) {
            radio_snap_ret = lora_receiver_get_snapshot(&radio_snapshot);
        }

        if (radio_snap_ret == ESP_OK) {
            print_charger_radio_data(&radio_snapshot);
            print_solar_radio_data(&radio_snapshot);
        } else {
            printf("\n[ERROR] LoRa RX unavailable: init=%s snapshot=%s\n",
                   esp_err_to_name(lora_ret),
                   esp_err_to_name(radio_snap_ret));
            memset(&radio_snapshot, 0, sizeof(radio_snapshot));
        }

        printf("\n================ INVERTER DATA =======================\n");
        bool has_charger_power = false;
        bool has_solar_power = false;
        float charger_power_w = 0.0f;
        float solar_power_w = 0.0f;

        if (radio_snap_ret == ESP_OK) {
            has_charger_power = snapshot_float_for_sequence(&radio_snapshot, 7, &charger_power_w);
            has_solar_power = radio_snapshot.has_solar_pv;
            solar_power_w = has_solar_power ? radio_snapshot.solar_p_out_w : 0.0f;
        }

        float battery_power_w = (has_bess_current && has_bess_voltage)
                                    ? bess_current_a * bess_battery_voltage_v
                                    : 0.0f;
                                    
        inverter_loss_result_t inverter_loss =
            inverter_loss_calculate(bess_current_a,
                                    has_charger_power,
                                    charger_power_w,
                                    has_solar_power,
                                    solar_power_w);
                                    
        // 2. REVERTED back to your correct 4-parameter implementation! 
        inverter_thermal_result_t inverter_thermal =
            inverter_thermal_model_update(inverter_loss.valid ? inverter_loss.p_loss_w : 0.0f,
                                          has_bess_sht30 ? bess_sht30_temperature_c : 0.0f,
                                          bess_pt1000_temperature_c,
                                          has_bess_pt1000);

        printf("%-22s: %s\n", "Inverter Mode", inverter_loss_mode_text(inverter_loss.mode));
        printf("%-22s: %.2f W\n", "Battery Power", battery_power_w);
        printf("%-22s: %s\n", "Charger Power Valid", has_charger_power ? "yes" : "no");
        printf("%-22s: %.2f W\n", "Charger Power", charger_power_w);
        printf("%-22s: %s\n", "Solar Power Valid", has_solar_power ? "yes" : "no");
        printf("%-22s: %.2f W\n", "Solar P_out", solar_power_w);
        printf("%-22s: %.2f W\n", "Inverter P_loss", inverter_loss.valid ? inverter_loss.p_loss_w : 0.0f);
        printf("%-22s: %s\n", "Thermal Ready", inverter_thermal.prediction_ready ? "yes" : "no");
        printf("%-22s: %.2f C\n", "Inverter Pred Temp", inverter_thermal.predicted_temperature_c);
        printf("%-22s: %.2f C\n", "Inverter Real Temp", inverter_thermal.pt1000_temperature_c);

        send_api_telemetry(api_uart_ready,
                           has_bess_current, bess_current_a, bess_current_adc_v, bess_current_delta_v,
                           has_bess_voltage, bess_battery_voltage_v, bess_battery_adc_v, bess_battery_raw,
                           has_bess_pt1000, bess_pt1000_temperature_c,
                           has_bess_sht30, bess_sht30_temperature_c, bess_sht30_humidity_percent,
                           has_bess_mic, bess_mic_frequency_hz, bess_mic_level_dbfs,
                           has_bess_tcrt, tcrt_values,
                           has_bess_ds18b20, ds18b20_values, ds18b20_count,
                           &radio_snapshot, &inverter_loss, &inverter_thermal);

        printf("========================================================\n");
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
