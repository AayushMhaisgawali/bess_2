#include "nrf24_receiver.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#define NRF_CE_PIN GPIO_NUM_45
#define NRF_CSN_PIN GPIO_NUM_48
#define NRF_SCK_PIN GPIO_NUM_39
#define NRF_MOSI_PIN GPIO_NUM_40
#define NRF_MISO_PIN GPIO_NUM_41

#define NRF_SPI_HOST SPI3_HOST
#define NRF_SPI_CLOCK_HZ (1000 * 1000)

// --- CONFIGURATIONS LOCKED TO NETWORK PROTOCOL ---
#define NRF_RF_CHANNEL 76
#define NRF_RF_SETUP_250KBPS_LOW_POWER 0x22  
#define NRF_SETUP_RETR_4000US_15_RETRY 0xFF
#define NRF_PACKET_TIMEOUT_US 10000000LL

#define REG_CONFIG 0x00
#define REG_EN_AA 0x01
#define REG_EN_RXADDR 0x02
#define REG_SETUP_AW 0x03
#define REG_SETUP_RETR 0x04
#define REG_RF_CH 0x05
#define REG_RF_SETUP 0x06
#define REG_STATUS 0x07
#define REG_RX_ADDR_P0 0x0A
#define REG_RX_ADDR_P1 0x0B
#define REG_RX_PW_P0 0x11
#define REG_FIFO_STATUS 0x17
#define REG_DYNPD 0x1C
#define REG_FEATURE 0x1D

#define CMD_R_REGISTER 0x00
#define CMD_W_REGISTER 0x20
#define CMD_ACTIVATE 0x50
#define CMD_R_RX_PL_WID 0x60
#define CMD_R_RX_PAYLOAD 0x61
#define CMD_FLUSH_TX 0xE1
#define CMD_FLUSH_RX 0xE2
#define CMD_NOP 0xFF

#define CONFIG_EN_CRC (1U << 3)
#define CONFIG_CRCO (1U << 2)
#define CONFIG_PWR_UP (1U << 1)
#define CONFIG_PRIM_RX (1U << 0)

#define STATUS_RX_DR (1U << 6)
#define STATUS_TX_DS (1U << 5)
#define STATUS_MAX_RT (1U << 4)
#define STATUS_CLEAR_MASK (STATUS_RX_DR | STATUS_TX_DS | STATUS_MAX_RT)

#define FIFO_RX_EMPTY (1U << 0)

static const char *TAG = "NRF24_RX";

static const uint8_t charger_addr[5] = {0xE7, 0x3A, 0x3A, 0x3A, 0x3A};
static const uint8_t solar_addr[5]   = {0xD7, 0x3A, 0x3A, 0x3A, 0x3A};

static spi_device_handle_t s_nrf;
static bool s_initialized;
static bool s_has_data;
static uint32_t s_packet_count;
static uint16_t s_sender_sequence;
static uint8_t s_flags;
static int64_t s_last_packet_time_us;
static nrf24_labeled_entry_t s_entries[NRF24_TOTAL_CHARGER_PACKETS];

static bool s_has_solar_environment;
static nrf24_labeled_entry_t s_solar_environment;
static int64_t s_last_solar_environment_time_us;
static bool s_has_solar_pv;
static uint32_t s_solar_packet_count;
static uint8_t s_solar_expected_packets;
static int64_t s_last_solar_pv_time_us;
static nrf24_labeled_entry_t s_solar_entries[NRF24_TOTAL_SOLAR_PACKETS];
static float s_solar_measured_temp_c[NRF24_TOTAL_SOLAR_PACKETS];
static float s_solar_predicted_temp_c[NRF24_TOTAL_SOLAR_PACKETS];
static float s_solar_delta_temp_c[NRF24_TOTAL_SOLAR_PACKETS];
static float s_solar_dust_index_percent[NRF24_TOTAL_SOLAR_PACKETS];
static float s_solar_panel_power_w[NRF24_TOTAL_SOLAR_PACKETS];
static uint8_t s_solar_panel_fault[NRF24_TOTAL_SOLAR_PACKETS];
static float s_solar_ambient_temp_c;
static float s_solar_humidity_percent;
static float s_solar_irradiance_wm2;
static float s_solar_p_out_w;

static SemaphoreHandle_t s_rx_mutex = NULL;

static void ce(bool level) {
    gpio_set_level(NRF_CE_PIN, level ? 1 : 0);
}

// CRITICAL FIX: Changed to spi_device_polling_transmit to fix WDT crashes
static esp_err_t transfer(const uint8_t *tx, uint8_t *rx, size_t len) {
    spi_transaction_t transaction = {
        .length = len * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    return spi_device_polling_transmit(s_nrf, &transaction);
}

static esp_err_t command(uint8_t cmd) {
    uint8_t tx[1] = {cmd};
    uint8_t rx[1] = {0};
    return transfer(tx, rx, sizeof(tx));
}

static esp_err_t read_reg(uint8_t reg, uint8_t *value) {
    uint8_t tx[2] = {(uint8_t)(CMD_R_REGISTER | (reg & 0x1F)), CMD_NOP};
    uint8_t rx[2] = {0};
    ESP_RETURN_ON_ERROR(transfer(tx, rx, sizeof(tx)), TAG, "read reg failed");
    *value = rx[1];
    return ESP_OK;
}

static esp_err_t write_reg(uint8_t reg, uint8_t value) {
    uint8_t tx[2] = {(uint8_t)(CMD_W_REGISTER | (reg & 0x1F)), value};
    uint8_t rx[2] = {0};
    return transfer(tx, rx, sizeof(tx));
}

static esp_err_t write_reg_bytes(uint8_t reg, const uint8_t *data, size_t len) {
    uint8_t tx[6] = {0};
    uint8_t rx[6] = {0};
    tx[0] = CMD_W_REGISTER | (reg & 0x1F);
    memcpy(&tx[1], data, len);
    return transfer(tx, rx, len + 1);
}

static esp_err_t read_status(uint8_t *status) {
    uint8_t tx[1] = {CMD_NOP};
    uint8_t rx[1] = {0};
    ESP_RETURN_ON_ERROR(transfer(tx, rx, sizeof(tx)), TAG, "read status failed");
    *status = rx[0];
    return ESP_OK;
}

static esp_err_t clear_status(void) {
    return write_reg(REG_STATUS, STATUS_CLEAR_MASK);
}

static esp_err_t activate_features(void) {
    uint8_t tx[2] = {CMD_ACTIVATE, 0x73};
    uint8_t rx[2] = {0};
    return transfer(tx, rx, sizeof(tx));
}

static esp_err_t read_payload_width(uint8_t *payload_width) {
    uint8_t tx[2] = {CMD_R_RX_PL_WID, CMD_NOP};
    uint8_t rx[2] = {0};
    ESP_RETURN_ON_ERROR(transfer(tx, rx, sizeof(tx)), TAG, "read payload width failed");
    *payload_width = rx[1];
    return ESP_OK;
}

static esp_err_t read_payload_bytes(uint8_t payload[NRF24_PAYLOAD_SIZE], uint8_t payload_width) {
    uint8_t tx[1 + NRF24_PAYLOAD_SIZE] = {0};
    uint8_t rx[1 + NRF24_PAYLOAD_SIZE] = {0};
    if (payload_width == 0 || payload_width > NRF24_PAYLOAD_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }
    tx[0] = CMD_R_RX_PAYLOAD;
    // CRITICAL FIX: Only clock out exactly 1 + payload_width bytes to prevent NRF24 pointer corruption
    ESP_RETURN_ON_ERROR(transfer(tx, rx, 1 + payload_width), TAG, "read payload failed");
    memcpy(payload, &rx[1], payload_width);
    return ESP_OK;
}

static bool is_empty_payload_bytes(const uint8_t payload[NRF24_PAYLOAD_SIZE]) {
    for (size_t i = 0; i < NRF24_PAYLOAD_SIZE; i++) {
        if (payload[i] != 0x00) return false;
    }
    return true;
}

static void set_entry(nrf24_labeled_entry_t entries[NRF24_TOTAL_CHARGER_PACKETS], uint8_t index, const char *label, float value) {
    if (index >= NRF24_TOTAL_CHARGER_PACKETS) return;
    entries[index].present = true;
    entries[index].sequence = index + 1;
    snprintf(entries[index].text, sizeof(entries[index].text), "%s:%.3f", label, value);
}

static void store_packet(const nrf24_charger_packet_t *packet) {
    nrf24_labeled_entry_t entries[NRF24_TOTAL_CHARGER_PACKETS] = {0};
    set_entry(entries, 0, "pt1000_temp", packet->pt1000_temp_x100 / 100.0f);
    set_entry(entries, 1, "sht30_temp", packet->sht30_temp_x100 / 100.0f);
    set_entry(entries, 2, "sht30_humidity", packet->sht30_humidity_x100 / 100.0f);
    set_entry(entries, 3, "mic_hz", packet->mic_hz_x10 / 10.0f);
    set_entry(entries, 4, "current", packet->current_ma / 1000.0f);
    set_entry(entries, 5, "current_raw", packet->current_raw_ma / 1000.0f);
    set_entry(entries, 6, "power_est", packet->power_est_x100 / 100.0f);
    set_entry(entries, 7, "current_adc", packet->current_adc_mv / 1000.0f);
    set_entry(entries, 8, "current_bias", packet->current_bias_mv / 1000.0f);
    set_entry(entries, 9, "current_adc_rms", packet->current_adc_rms_uv / 1000000.0f);
    set_entry(entries, 10, "current_signal_rms", packet->current_signal_rms_uv / 1000000.0f);
    set_entry(entries, 11, "p_loss", packet->p_loss_x100 / 100.0f);
    set_entry(entries, 12, "pred_temp", packet->pred_temp_x100 / 100.0f);

    if (xSemaphoreTake(s_rx_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        memcpy(s_entries, entries, sizeof(s_entries));
        s_sender_sequence = packet->sequence;
        s_flags = packet->flags;
        s_last_packet_time_us = esp_timer_get_time();
        s_packet_count++;
        s_has_data = true;
        xSemaphoreGive(s_rx_mutex);
    }
}

static void store_solar_text_packet(const nrf24_text_packet_t *packet) {
    if (packet->sequence >= 1 && packet->sequence <= NRF24_TOTAL_SOLAR_PACKETS) {
        uint8_t index = (uint8_t)(packet->sequence - 1);
        if (xSemaphoreTake(s_rx_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            s_solar_entries[index].present = true;
            s_solar_entries[index].sequence = packet->sequence;
            memcpy(s_solar_entries[index].text, packet->text, sizeof(packet->text));
            s_solar_entries[index].text[NRF24_LABELED_TEXT_SIZE - 1] = '\0';
            s_solar_expected_packets = packet->total_packets;
            s_solar_packet_count++;
            s_has_solar_pv = true;
            s_last_solar_pv_time_us = esp_timer_get_time();
            xSemaphoreGive(s_rx_mutex);
        }
    }
}

static void store_solar_panel_packet(const nrf24_solar_panel_packet_t *packet) {
    if (packet->panel_index < 1 || packet->panel_index > NRF24_TOTAL_SOLAR_PACKETS) return;

    uint8_t index = (uint8_t)(packet->panel_index - 1);
    nrf24_labeled_entry_t entry = { .present = true, .sequence = packet->panel_index, .text = {0} };
    snprintf(entry.text, sizeof(entry.text), "T=%.2fC Dust=%.2f%% P=%.1fW", packet->measured_temp_x100 / 100.0f, packet->dust_index_x100 / 100.0f, packet->panel_power_x100 / 100.0f);

    if (xSemaphoreTake(s_rx_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        s_solar_entries[index] = entry;
        s_solar_measured_temp_c[index] = packet->measured_temp_x100 / 100.0f;
        s_solar_predicted_temp_c[index] = packet->predicted_temp_x100 / 100.0f;
        s_solar_delta_temp_c[index] = packet->delta_temp_x100 / 100.0f;
        s_solar_dust_index_percent[index] = packet->dust_index_x100 / 100.0f;
        s_solar_panel_power_w[index] = packet->panel_power_x100 / 100.0f;
        s_solar_panel_fault[index] = (packet->flags & 0x80) ? 1 : 0;
        s_solar_ambient_temp_c = packet->sht30_temp_x100 / 100.0f;
        s_solar_humidity_percent = packet->sht30_humidity_x100 / 100.0f;
        s_solar_irradiance_wm2 = packet->irradiance_x10 / 10.0f;
        
        s_solar_p_out_w = 0.0f;
        for (int i = 0; i < NRF24_TOTAL_SOLAR_PACKETS; i++) {
            if (s_solar_entries[i].present && !s_solar_panel_fault[i]) {
                s_solar_p_out_w += s_solar_panel_power_w[i];
            }
        }
        
        s_solar_environment.present = true;
        s_solar_environment.sequence = packet->sequence;
        snprintf(s_solar_environment.text, sizeof(s_solar_environment.text), "Amb=%.1fC Lux=%.0f", s_solar_ambient_temp_c, s_solar_irradiance_wm2);
        
        s_solar_expected_packets = NRF24_TOTAL_SOLAR_PACKETS;
        s_solar_packet_count++;
        s_has_solar_pv = true;
        s_has_solar_environment = true;
        s_last_solar_pv_time_us = esp_timer_get_time();
        s_last_solar_environment_time_us = s_last_solar_pv_time_us;
        xSemaphoreGive(s_rx_mutex);
    }
}

static esp_err_t nrf24_radio_init(void) {
    gpio_config_t ce_config = {
        .pin_bit_mask = 1ULL << NRF_CE_PIN,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&ce_config);
    ce(false);

    spi_bus_config_t bus_config = {
        .mosi_io_num = NRF_MOSI_PIN,
        .miso_io_num = NRF_MISO_PIN,
        .sclk_io_num = NRF_SCK_PIN,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 1 + NRF24_PAYLOAD_SIZE,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(NRF_SPI_HOST, &bus_config, SPI_DMA_CH_AUTO), TAG, "SPI bus failed");

    spi_device_interface_config_t dev_config = {
        .clock_speed_hz = NRF_SPI_CLOCK_HZ,
        .mode = 0,
        .spics_io_num = NRF_CSN_PIN,
        .queue_size = 1,
    };
    ESP_RETURN_ON_ERROR(spi_bus_add_device(NRF_SPI_HOST, &dev_config, &s_nrf), TAG, "SPI device failed");

    vTaskDelay(pdMS_TO_TICKS(100));

    command(CMD_FLUSH_TX);
    command(CMD_FLUSH_RX);
    clear_status();

    write_reg(REG_CONFIG, CONFIG_EN_CRC | CONFIG_CRCO | CONFIG_PWR_UP | CONFIG_PRIM_RX);
    write_reg(REG_EN_AA, 0x00);
    write_reg(REG_EN_RXADDR, 0x03);
    write_reg(REG_SETUP_AW, 0x03);
    write_reg(REG_SETUP_RETR, NRF_SETUP_RETR_4000US_15_RETRY);
    write_reg(REG_RF_CH, NRF_RF_CHANNEL);
    write_reg(REG_RF_SETUP, NRF_RF_SETUP_250KBPS_LOW_POWER);
    
    // CRITICAL FIX: Ensure FEATURE is actually enabled. Blindly activating toggles it OFF if it was already unlocked.
    write_reg(REG_FEATURE, 0x04);
    uint8_t feat_check = 0;
    read_reg(REG_FEATURE, &feat_check);
    if (feat_check == 0x00) {
        activate_features();
        write_reg(REG_FEATURE, 0x04);
    }
    
    write_reg(REG_DYNPD, 0x03);       
    
    write_reg_bytes(REG_RX_ADDR_P0, charger_addr, sizeof(charger_addr));
    write_reg_bytes(REG_RX_ADDR_P1, solar_addr, sizeof(solar_addr));

    vTaskDelay(pdMS_TO_TICKS(5));
    ce(true);
    vTaskDelay(pdMS_TO_TICKS(2));

    uint8_t config = 0, channel = 0, rf_setup = 0, dynpd = 0, feature = 0;
    read_reg(REG_CONFIG, &config);
    read_reg(REG_RF_CH, &channel);
    read_reg(REG_RF_SETUP, &rf_setup);
    read_reg(REG_DYNPD, &dynpd);
    read_reg(REG_FEATURE, &feature);

    ESP_LOGI(TAG, "NRF24 RX ready CE%d CSN%d SPI=%uHz CONFIG=0x%02X CH=%u RF=0x%02X DYNPD=0x%02X FEAT=0x%02X",
             NRF_CE_PIN, NRF_CSN_PIN, NRF_SPI_CLOCK_HZ, config, channel, rf_setup, dynpd, feature);

    return ESP_OK;
}

static void nrf24_rx_task(void *arg) {
    (void)arg;
    int64_t last_diag_time_us = esp_timer_get_time();
    ce(true); 

    while (true) {
        uint8_t status = 0;
        uint8_t fifo = FIFO_RX_EMPTY;

        if (read_status(&status) == ESP_OK && read_reg(REG_FIFO_STATUS, &fifo) == ESP_OK) {
            
            // CRITICAL FIX: Loop correctly drains ALL pending packets in the FIFO, preventing overflows
            while (!(fifo & FIFO_RX_EMPTY)) {
                uint8_t payload[NRF24_PAYLOAD_SIZE] = {0};
                uint8_t payload_width = 0;

                if (read_payload_width(&payload_width) != ESP_OK || payload_width == 0 || payload_width > NRF24_PAYLOAD_SIZE) {
                    command(CMD_FLUSH_RX);
                    break;
                } 
                
                if (read_payload_bytes(payload, payload_width) == ESP_OK) {
                    if (!is_empty_payload_bytes(payload)) {
                        if (payload[0] == NRF24_PACKET_TYPE_CHARGER) {
                            nrf24_charger_packet_t packet;
                            size_t copy_len = (payload_width < sizeof(packet)) ? payload_width : sizeof(packet);
                            memset(&packet, 0, sizeof(packet));
                            memcpy(&packet, payload, copy_len);
                            store_packet(&packet);
                        } 
                        else if (payload[0] == NRF24_PACKET_TYPE_SOLAR_PANEL) {
                            nrf24_solar_panel_packet_t packet;
                            size_t copy_len = (payload_width < sizeof(packet)) ? payload_width : sizeof(packet);
                            memset(&packet, 0, sizeof(packet));
                            memcpy(&packet, payload, copy_len);
                            store_solar_panel_packet(&packet);
                        } 
                        else if (payload[0] == NRF24_PACKET_TYPE_SOLAR_PV_TEXT) {
                            nrf24_text_packet_t packet;
                            size_t copy_len = (payload_width < sizeof(packet)) ? payload_width : sizeof(packet);
                            memset(&packet, 0, sizeof(packet));
                            memcpy(&packet, payload, copy_len);
                            store_solar_text_packet(&packet);
                        }
                    }
                }
                
                // Fetch updated FIFO status for the next iteration
                read_reg(REG_FIFO_STATUS, &fifo);
            }

            if (status & STATUS_CLEAR_MASK) {
                clear_status();
            }
        }

        int64_t now_us = esp_timer_get_time();
        if ((now_us - last_diag_time_us) >= 5000000LL) {
            uint32_t charger_count = 0, solar_count = 0;
            if (xSemaphoreTake(s_rx_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                charger_count = s_packet_count;
                solar_count = s_solar_packet_count;
                xSemaphoreGive(s_rx_mutex);
            }
            ESP_LOGI(TAG, "Polling Heartbeat STATUS=0x%02X FIFO=0x%02X Charger_pkts=%lu Solar_pkts=%lu",
                     status, fifo, (unsigned long)charger_count, (unsigned long)solar_count);
            last_diag_time_us = now_us;
        }

        // CRITICAL FIX: Increased delay ensures the IDLE task is properly serviced so FreeRTOS Watchdog doesn't reset CPU 0
        vTaskDelay(pdMS_TO_TICKS(20)); 
    }
}

esp_err_t nrf24_receiver_init(void) {
    if (s_initialized) return ESP_OK;

    s_rx_mutex = xSemaphoreCreateMutex();
    if (s_rx_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create RX Mutex");
        return ESP_ERR_NO_MEM;
    }

    ESP_RETURN_ON_ERROR(nrf24_radio_init(), TAG, "radio init failed");
    if (xTaskCreate(nrf24_rx_task, "nrf24_rx", 4096, NULL, 5, NULL) != pdPASS) return ESP_ERR_NO_MEM;
    s_initialized = true;
    return ESP_OK;
}

esp_err_t nrf24_receiver_get_snapshot(nrf24_receiver_snapshot_t *snapshot) {
    if (snapshot == NULL) return ESP_ERR_INVALID_ARG;
    memset(snapshot, 0, sizeof(*snapshot));
    if (!s_initialized) return ESP_ERR_INVALID_STATE;

    int64_t now_us = esp_timer_get_time();
    
    if (xSemaphoreTake(s_rx_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        snapshot->packet_count = s_packet_count;
        snapshot->expected_packets = NRF24_TOTAL_CHARGER_PACKETS;
        snapshot->sender_sequence = s_sender_sequence;
        snapshot->flags = s_flags;
        memcpy(snapshot->entries, s_entries, sizeof(s_entries));
        snapshot->solar_environment = s_solar_environment;
        snapshot->solar_packet_count = s_solar_packet_count;
        snapshot->solar_expected_packets = s_solar_expected_packets;
        memcpy(snapshot->solar_entries, s_solar_entries, sizeof(s_solar_entries));
        memcpy(snapshot->solar_measured_temp_c, s_solar_measured_temp_c, sizeof(s_solar_measured_temp_c));
        memcpy(snapshot->solar_predicted_temp_c, s_solar_predicted_temp_c, sizeof(s_solar_predicted_temp_c));
        memcpy(snapshot->solar_delta_temp_c, s_solar_delta_temp_c, sizeof(s_solar_delta_temp_c));
        memcpy(snapshot->solar_dust_index_percent, s_solar_dust_index_percent, sizeof(s_solar_dust_index_percent));
        memcpy(snapshot->solar_panel_power_w, s_solar_panel_power_w, sizeof(s_solar_panel_power_w));
        memcpy(snapshot->solar_panel_fault, s_solar_panel_fault, sizeof(s_solar_panel_fault));
        snapshot->solar_ambient_temp_c = s_solar_ambient_temp_c;
        snapshot->solar_humidity_percent = s_solar_humidity_percent;
        snapshot->solar_irradiance_wm2 = s_solar_irradiance_wm2;
        snapshot->solar_p_out_w = s_solar_p_out_w;
        
        bool has_data = s_has_data;
        bool has_solar_environment = s_has_solar_environment;
        bool has_solar_pv = s_has_solar_pv;
        int64_t last_packet_time_us = s_last_packet_time_us;
        int64_t last_solar_environment_time_us = s_last_solar_environment_time_us;
        int64_t last_solar_pv_time_us = s_last_solar_pv_time_us;
        
        xSemaphoreGive(s_rx_mutex);

        snapshot->has_data = has_data && ((now_us - last_packet_time_us) <= NRF_PACKET_TIMEOUT_US);
        snapshot->age_ms = has_data ? (uint32_t)((now_us - last_packet_time_us) / 1000) : 0;
        snapshot->has_solar_environment = has_solar_environment && ((now_us - last_solar_environment_time_us) <= NRF_PACKET_TIMEOUT_US);
        snapshot->has_solar_pv = has_solar_pv && ((now_us - last_solar_pv_time_us) <= NRF_PACKET_TIMEOUT_US);
        snapshot->solar_age_ms = has_solar_pv ? (uint32_t)((now_us - last_solar_pv_time_us) / 1000) : 0;
        
        return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}