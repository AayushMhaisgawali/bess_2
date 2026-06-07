#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "current_sensor.h"
#include "ds18b20_sensor.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "inmp441_fft.h"
#include "inverter_loss.h"
#include "inverter_thermal_model.h"
#include "nrf24_receiver.h"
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

static bool snapshot_float_for_sequence(const nrf24_receiver_snapshot_t *snapshot, uint8_t sequence, float *value)
{
    if (snapshot == NULL || value == NULL || sequence < 1 || sequence > NRF24_TOTAL_CHARGER_PACKETS) {
        return false;
    }

    const nrf24_labeled_entry_t *entry = &snapshot->entries[sequence - 1];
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
static void print_charger_nrf_data(const nrf24_receiver_snapshot_t *snapshot)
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

    for (int i = 0; i < NRF24_TOTAL_CHARGER_PACKETS; i++) {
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
static void print_solar_nrf_data(const nrf24_receiver_snapshot_t *snapshot)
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

    for (int i = 0; i < NRF24_TOTAL_SOLAR_PACKETS; i++) {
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

void app_main(void)
{
    printf("\n========================================\n");
    printf(" BESS LOCAL SENSORS + CHARGER/SOLAR NRF RX\n");
    printf("========================================\n");
    printf("NRF24 RX: CE GPIO45, CSN GPIO48, SCK GPIO39, MOSI GPIO40, MISO GPIO41\n");
    printf("NRF24: CH=76, 250kbps, reduced PA, shared address, no ACK, fixed 32-byte payload, SPI=500kHz\n");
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

    esp_err_t nrf_ret = nrf24_receiver_init();
    print_init_status("NRF24 Charger/Solar RX", nrf_ret);

    inverter_thermal_model_init();

    while (1) {
        bool has_bess_current = false;
        bool has_bess_voltage = false;
        bool has_bess_pt1000 = false;
        bool has_bess_sht30 = false;
        float bess_current_a = 0.0f;
        float bess_battery_voltage_v = 0.0f;
        float bess_pt1000_temperature_c = 0.0f;
        float bess_sht30_temperature_c = 0.0f;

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
                printf("%-22s: %s\n", "BESS Mic Valid", has_frequency ? "yes" : "no");
                printf("%-22s: %.2f Hz\n", "BESS Mic Frequency", frequency_hz);
                printf("%-22s: %.2f dBFS\n", "BESS Mic Level", level_dbfs);
            } else {
                printf("%-22s: read failed (%s)\n", "BESS Mic", esp_err_to_name(ret));
            }
        }

        if (tcrt_ret == ESP_OK) {
            uint8_t tcrt_values[TCRT5000_NUM_SENSORS] = {0};
            esp_err_t ret = TCRT5000_read_values(tcrt_values);
            if (ret == ESP_OK) {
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
            float temperatures[DS18B20_SENSOR_MAX_DEVICES] = {0};
            int sensor_count = 0;
            esp_err_t ret = ds18b20_sensor_read_all(temperatures, &sensor_count);
            if (ret == ESP_OK) {
                printf("%-22s: %d\n", "BESS DS18B20 Count", sensor_count);
                for (int i = 0; i < sensor_count && i < DS18B20_SENSOR_MAX_DEVICES; i++) {
                    printf("BESS DS18B20 Sensor[%d]: %.2f C\n", i, temperatures[i]);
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
                printf("%-22s: %.2f V\n", "BESS Battery Voltage", battery_voltage);
                printf("%-22s: %.3f V\n", "BESS Battery ADC", adc_voltage);
                printf("%-22s: %d\n", "BESS Battery Raw", raw_average);
            } else {
                printf("%-22s: read failed (%s)\n", "BESS Voltage", esp_err_to_name(ret));
            }
        }

        // 1. One synchronized snapshot captures all packet data at this instant
        nrf24_receiver_snapshot_t master_snapshot;
        esp_err_t nrf_snap_ret = ESP_ERR_INVALID_STATE;

        if (nrf_ret == ESP_OK) {
            nrf_snap_ret = nrf24_receiver_get_snapshot(&master_snapshot);
        }

        if (nrf_snap_ret == ESP_OK) {
            print_charger_nrf_data(&master_snapshot);
            print_solar_nrf_data(&master_snapshot);
        } else {
            printf("\n[ERROR] NRF24 RX unavailable: init=%s snapshot=%s\n",
                   esp_err_to_name(nrf_ret),
                   esp_err_to_name(nrf_snap_ret));
            memset(&master_snapshot, 0, sizeof(master_snapshot));
        }

        printf("\n================ INVERTER DATA =======================\n");
        bool has_charger_power = false;
        bool has_solar_power = false;
        float charger_power_w = 0.0f;
        float solar_power_w = 0.0f;

        if (nrf_snap_ret == ESP_OK) {
            has_charger_power = snapshot_float_for_sequence(&master_snapshot, 7, &charger_power_w);
            has_solar_power = master_snapshot.has_solar_pv;
            solar_power_w = has_solar_power ? master_snapshot.solar_p_out_w : 0.0f;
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

        printf("========================================================\n");
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
