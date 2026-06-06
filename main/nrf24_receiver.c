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

#define NRF_CE_PIN GPIO_NUM_45
#define NRF_CSN_PIN GPIO_NUM_48
#define NRF_SCK_PIN GPIO_NUM_39
#define NRF_MOSI_PIN GPIO_NUM_40
#define NRF_MISO_PIN GPIO_NUM_41

#define NRF_SPI_HOST SPI3_HOST
#define NRF_SPI_CLOCK_HZ (1000 * 1000)

#define NRF_RF_CHANNEL 76
#define NRF_RF_SETUP_250KBPS_LOW_POWER 0x26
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
static const uint8_t pipe_addr[5] = {0xE7, 0xE7, 0xE7, 0xE7, 0xE7};

static spi_device_handle_t s_nrf;
static bool s_initialized;
static bool s_has_data;
static uint32_t s_packet_count;
static uint16_t s_sender_sequence;
static uint8_t s_flags;
static int64_t s_last_packet_time_us;
static int64_t s_last_drop_log_time_us;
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
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static void ce(bool level)
{
    gpio_set_level(NRF_CE_PIN, level ? 1 : 0);
}

static esp_err_t transfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    spi_transaction_t transaction = {
        .length = len * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    return spi_device_polling_transmit(s_nrf, &transaction);
}

static esp_err_t command(uint8_t cmd)
{
    uint8_t tx[1] = {cmd};
    uint8_t rx[1] = {0};
    return transfer(tx, rx, sizeof(tx));
}

static esp_err_t read_reg(uint8_t reg, uint8_t *value)
{
    uint8_t tx[2] = {(uint8_t)(CMD_R_REGISTER | (reg & 0x1F)), CMD_NOP};
    uint8_t rx[2] = {0};

    ESP_RETURN_ON_ERROR(transfer(tx, rx, sizeof(tx)), TAG, "read reg failed");
    *value = rx[1];
    return ESP_OK;
}

static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {(uint8_t)(CMD_W_REGISTER | (reg & 0x1F)), value};
    uint8_t rx[2] = {0};
    return transfer(tx, rx, sizeof(tx));
}

static esp_err_t write_reg_bytes(uint8_t reg, const uint8_t *data, size_t len)
{
    uint8_t tx[6] = {0};
    uint8_t rx[6] = {0};

    tx[0] = CMD_W_REGISTER | (reg & 0x1F);
    memcpy(&tx[1], data, len);
    return transfer(tx, rx, len + 1);
}

static esp_err_t read_status(uint8_t *status)
{
    uint8_t tx[1] = {CMD_NOP};
    uint8_t rx[1] = {0};

    ESP_RETURN_ON_ERROR(transfer(tx, rx, sizeof(tx)), TAG, "read status failed");
    *status = rx[0];
    return ESP_OK;
}

static esp_err_t clear_status(void)
{
    return write_reg(REG_STATUS, STATUS_CLEAR_MASK);
}

static esp_err_t activate_features(void)
{
    uint8_t tx[2] = {CMD_ACTIVATE, 0x73};
    uint8_t rx[2] = {0};
    return transfer(tx, rx, sizeof(tx));
}

static esp_err_t read_payload_width(uint8_t *payload_width)
{
    uint8_t tx[2] = {CMD_R_RX_PL_WID, CMD_NOP};
    uint8_t rx[2] = {0};

    ESP_RETURN_ON_ERROR(transfer(tx, rx, sizeof(tx)), TAG, "read payload width failed");
    *payload_width = rx[1];
    return ESP_OK;
}

static esp_err_t read_payload_bytes(uint8_t payload[NRF24_PAYLOAD_SIZE], uint8_t payload_width)
{
    uint8_t tx[1 + NRF24_PAYLOAD_SIZE] = {0};
    uint8_t rx[1 + NRF24_PAYLOAD_SIZE] = {0};

    if (payload_width == 0 || payload_width > NRF24_PAYLOAD_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }

    tx[0] = CMD_R_RX_PAYLOAD;
    ESP_RETURN_ON_ERROR(transfer(tx, rx, sizeof(tx)), TAG, "read payload failed");
    memcpy(payload, &rx[1], payload_width);
    return ESP_OK;
}

static bool is_empty_payload(const nrf24_charger_packet_t *packet)
{
    const uint8_t *bytes = (const uint8_t *)packet;

    for (size_t i = 0; i < sizeof(*packet); i++) {
        if (bytes[i] != 0x00) {
            return false;
        }
    }

    return true;
}

static bool is_empty_payload_bytes(const uint8_t payload[NRF24_PAYLOAD_SIZE])
{
    for (size_t i = 0; i < NRF24_PAYLOAD_SIZE; i++) {
        if (payload[i] != 0x00) {
            return false;
        }
    }

    return true;
}

static bool is_printable_payload(const uint8_t *payload, uint8_t payload_width)
{
    if (payload == NULL || payload_width == 0) {
        return false;
    }

    for (uint8_t i = 0; i < payload_width; i++) {
        if (payload[i] == '\0') {
            return i > 0;
        }

        if (payload[i] < 0x20 || payload[i] > 0x7E) {
            return false;
        }
    }

    return true;
}

static void set_entry(nrf24_labeled_entry_t entries[NRF24_TOTAL_CHARGER_PACKETS],
                      uint8_t index,
                      const char *label,
                      float value)
{
    if (index >= NRF24_TOTAL_CHARGER_PACKETS) {
        return;
    }

    entries[index].present = true;
    entries[index].sequence = index + 1;
    snprintf(entries[index].text, sizeof(entries[index].text), "%s:%.3f", label, value);
}

static void store_packet(const nrf24_charger_packet_t *packet)
{
    if (is_empty_payload(packet)) {
        return;
    }

    if (packet->type != NRF24_PACKET_TYPE_CHARGER) {
        int64_t now_us = esp_timer_get_time();

        if ((now_us - s_last_drop_log_time_us) >= 2000000LL) {
            ESP_LOGW(TAG, "Dropped packet type=0x%02X expected=0x%02X", packet->type, NRF24_PACKET_TYPE_CHARGER);
            s_last_drop_log_time_us = now_us;
        }

        return;
    }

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

    portENTER_CRITICAL(&s_lock);
    memcpy(s_entries, entries, sizeof(s_entries));
    s_sender_sequence = packet->sequence;
    s_flags = packet->flags;
    s_last_packet_time_us = esp_timer_get_time();
    s_packet_count++;
    s_has_data = true;
    portEXIT_CRITICAL(&s_lock);

    ESP_LOGI(TAG,
             "RX seq=%u flags=0x%02X PT=%.2f SHT=%.2f H=%.2f Mic=%.1fHz I=%.3fA P=%.2fW Ploss=%.2f Pred=%.2f",
             packet->sequence,
             packet->flags,
             packet->pt1000_temp_x100 / 100.0f,
             packet->sht30_temp_x100 / 100.0f,
             packet->sht30_humidity_x100 / 100.0f,
             packet->mic_hz_x10 / 10.0f,
             packet->current_ma / 1000.0f,
             packet->power_est_x100 / 100.0f,
             packet->p_loss_x100 / 100.0f,
             packet->pred_temp_x100 / 100.0f);
}

static void store_solar_text_packet(const nrf24_text_packet_t *packet)
{
    if (packet->type == NRF24_PACKET_TYPE_SOLAR_PANEL &&
        packet->sequence == 1 &&
        packet->total_packets == 1) {
        portENTER_CRITICAL(&s_lock);
        s_solar_environment.present = true;
        s_solar_environment.sequence = packet->sequence;
        memcpy(s_solar_environment.text, packet->text, sizeof(packet->text));
        s_solar_environment.text[NRF24_LABELED_TEXT_SIZE - 1] = '\0';
        s_has_solar_environment = true;
        s_last_solar_environment_time_us = esp_timer_get_time();
        portEXIT_CRITICAL(&s_lock);

        ESP_LOGI(TAG, "SOLAR ENV %s", s_solar_environment.text);
        return;
    }

    if (packet->type == NRF24_PACKET_TYPE_SOLAR_PV_TEXT &&
        packet->sequence >= 1 &&
        packet->sequence <= NRF24_TOTAL_SOLAR_PACKETS) {
        uint8_t index = (uint8_t)(packet->sequence - 1);

        portENTER_CRITICAL(&s_lock);
        s_solar_entries[index].present = true;
        s_solar_entries[index].sequence = packet->sequence;
        memcpy(s_solar_entries[index].text, packet->text, sizeof(packet->text));
        s_solar_entries[index].text[NRF24_LABELED_TEXT_SIZE - 1] = '\0';
        s_solar_expected_packets = packet->total_packets;
        s_solar_packet_count++;
        s_has_solar_pv = true;
        s_last_solar_pv_time_us = esp_timer_get_time();
        portEXIT_CRITICAL(&s_lock);

        ESP_LOGI(TAG, "SOLAR RX[%u/%u] %s", packet->sequence, packet->total_packets, s_solar_entries[index].text);
        return;
    }

    int64_t now_us = esp_timer_get_time();
    if ((now_us - s_last_drop_log_time_us) >= 2000000LL) {
        ESP_LOGW(TAG, "Dropped text packet type=0x%02X seq=%u total=%u",
                 packet->type,
                 packet->sequence,
                 packet->total_packets);
        s_last_drop_log_time_us = now_us;
    }
}

static void store_solar_panel_packet(const nrf24_solar_panel_packet_t *packet)
{
    if (packet->type != NRF24_PACKET_TYPE_SOLAR_PANEL ||
        packet->panel_index < 1 ||
        packet->panel_index > NRF24_TOTAL_SOLAR_PACKETS) {
        int64_t now_us = esp_timer_get_time();

        if ((now_us - s_last_drop_log_time_us) >= 2000000LL) {
            ESP_LOGW(TAG,
                     "Dropped solar panel packet type=0x%02X panel=%u",
                     packet->type,
                     packet->panel_index);
            s_last_drop_log_time_us = now_us;
        }

        return;
    }

    uint8_t index = (uint8_t)(packet->panel_index - 1);
    nrf24_labeled_entry_t entry = {
        .present = true,
        .sequence = packet->panel_index,
        .text = {0},
    };
    snprintf(entry.text,
             sizeof(entry.text),
             "T=%.2fC Dust=%.2f%% P=%.1fW",
             packet->measured_temp_x100 / 100.0f,
             packet->dust_index_x100 / 100.0f,
             packet->panel_power_x100 / 100.0f);

    portENTER_CRITICAL(&s_lock);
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
    s_solar_expected_packets = NRF24_TOTAL_SOLAR_PACKETS;
    s_solar_packet_count++;
    s_has_solar_pv = true;
    s_last_solar_pv_time_us = esp_timer_get_time();
    portEXIT_CRITICAL(&s_lock);

    ESP_LOGI(TAG,
             "SOLAR PV%u seq=%u T=%.2fC Pred=%.2fC Dust=%.2f%% P=%.1fW",
             packet->panel_index,
             packet->sequence,
             packet->measured_temp_x100 / 100.0f,
             packet->predicted_temp_x100 / 100.0f,
             packet->dust_index_x100 / 100.0f,
             packet->panel_power_x100 / 100.0f);
}

static esp_err_t nrf24_radio_init(void)
{
    gpio_config_t ce_config = {
        .pin_bit_mask = 1ULL << NRF_CE_PIN,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&ce_config), TAG, "CE config failed");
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

    ESP_RETURN_ON_ERROR(command(CMD_FLUSH_TX), TAG, "flush tx failed");
    ESP_RETURN_ON_ERROR(command(CMD_FLUSH_RX), TAG, "flush rx failed");
    ESP_RETURN_ON_ERROR(clear_status(), TAG, "clear status failed");

    ESP_RETURN_ON_ERROR(write_reg(REG_CONFIG, CONFIG_EN_CRC | CONFIG_CRCO | CONFIG_PWR_UP | CONFIG_PRIM_RX),
                        TAG,
                        "config failed");
    ESP_RETURN_ON_ERROR(write_reg(REG_EN_AA, 0x01), TAG, "ack failed");
    ESP_RETURN_ON_ERROR(write_reg(REG_EN_RXADDR, 0x01), TAG, "rxaddr failed");
    ESP_RETURN_ON_ERROR(write_reg(REG_SETUP_AW, 0x03), TAG, "addr width failed");
    ESP_RETURN_ON_ERROR(write_reg(REG_SETUP_RETR, NRF_SETUP_RETR_4000US_15_RETRY), TAG, "retry failed");
    ESP_RETURN_ON_ERROR(write_reg(REG_RF_CH, NRF_RF_CHANNEL), TAG, "channel failed");
    ESP_RETURN_ON_ERROR(write_reg(REG_RF_SETUP, NRF_RF_SETUP_250KBPS_LOW_POWER), TAG, "rf setup failed");
    ESP_ERROR_CHECK_WITHOUT_ABORT(activate_features());
    ESP_RETURN_ON_ERROR(write_reg(REG_DYNPD, 0x01), TAG, "dynpd failed");
    ESP_RETURN_ON_ERROR(write_reg(REG_FEATURE, 0x04), TAG, "feature failed");
    ESP_RETURN_ON_ERROR(write_reg_bytes(REG_RX_ADDR_P0, pipe_addr, sizeof(pipe_addr)), TAG, "rx addr failed");

    vTaskDelay(pdMS_TO_TICKS(5));
    ce(true);
    vTaskDelay(pdMS_TO_TICKS(2));

    uint8_t config = 0;
    uint8_t channel = 0;
    uint8_t rf_setup = 0;
    uint8_t dynpd = 0;
    uint8_t feature = 0;
    ESP_RETURN_ON_ERROR(read_reg(REG_CONFIG, &config), TAG, "config read failed");
    ESP_RETURN_ON_ERROR(read_reg(REG_RF_CH, &channel), TAG, "channel read failed");
    ESP_RETURN_ON_ERROR(read_reg(REG_RF_SETUP, &rf_setup), TAG, "rf read failed");
    ESP_RETURN_ON_ERROR(read_reg(REG_DYNPD, &dynpd), TAG, "dynpd read failed");
    ESP_RETURN_ON_ERROR(read_reg(REG_FEATURE, &feature), TAG, "feature read failed");

    ESP_LOGI(TAG,
             "NRF24 RX ready CE45 CSN48 SCK39 MOSI40 MISO41 SPI=%uHz CONFIG=0x%02X CH=%u RF=0x%02X DYNPD=0x%02X FEATURE=0x%02X ACK DPL",
             NRF_SPI_CLOCK_HZ,
             config,
             channel,
             rf_setup,
             dynpd,
             feature);

    if (config == 0x00 || config == 0xFF || channel != NRF_RF_CHANNEL || (dynpd & 0x01) == 0 || (feature & 0x04) == 0) {
        ESP_LOGE(TAG, "NRF24 init check failed. Check VCC=3.3V, GND, CE45, CSN48, SCK39, MOSI40, MISO41");
        return ESP_FAIL;
    }

    return ESP_OK;
}

static void nrf24_rx_task(void *arg)
{
    (void)arg;
    int64_t last_diag_time_us = 0;

    while (true) {
        uint8_t status = 0;
        uint8_t fifo = FIFO_RX_EMPTY;

        if (read_status(&status) == ESP_OK && read_reg(REG_FIFO_STATUS, &fifo) == ESP_OK) {
            while (!(fifo & FIFO_RX_EMPTY)) {
                uint8_t payload[NRF24_PAYLOAD_SIZE] = {0};
                uint8_t payload_width = 0;

                if (read_payload_width(&payload_width) != ESP_OK || payload_width == 0 || payload_width > NRF24_PAYLOAD_SIZE) {
                    ESP_LOGW(TAG, "Bad DPL width=%u; flushing RX", payload_width);
                    command(CMD_FLUSH_RX);
                    clear_status();
                    break;
                }

                if (read_payload_bytes(payload, payload_width) == ESP_OK) {
                    if (is_empty_payload_bytes(payload)) {
                        command(CMD_FLUSH_RX);
                        clear_status();
                        break;
                    }

                    if (payload[0] == NRF24_PACKET_TYPE_CHARGER) {
                        if (payload_width != sizeof(nrf24_charger_packet_t)) {
                            ESP_LOGW(TAG,
                                     "Dropped charger payload width=%u expected=%u",
                                     payload_width,
                                     (unsigned int)sizeof(nrf24_charger_packet_t));
                            clear_status();
                            read_reg(REG_FIFO_STATUS, &fifo);
                            continue;
                        }
                        nrf24_charger_packet_t packet;
                        memcpy(&packet, payload, sizeof(packet));
                        store_packet(&packet);
                    } else if (payload[0] == NRF24_PACKET_TYPE_SOLAR_PANEL) {
                        if (payload_width != sizeof(nrf24_solar_panel_packet_t)) {
                            ESP_LOGW(TAG,
                                     "Dropped solar payload width=%u expected=%u",
                                     payload_width,
                                     (unsigned int)sizeof(nrf24_solar_panel_packet_t));
                            clear_status();
                            read_reg(REG_FIFO_STATUS, &fifo);
                            continue;
                        }
                        nrf24_solar_panel_packet_t packet;
                        memcpy(&packet, payload, sizeof(packet));
                        store_solar_panel_packet(&packet);
                    } else if (payload[0] == NRF24_PACKET_TYPE_SOLAR_PV_TEXT) {
                        if (payload_width < sizeof(nrf24_text_packet_t)) {
                            ESP_LOGW(TAG, "Dropped short solar text payload width=%u", payload_width);
                            clear_status();
                            read_reg(REG_FIFO_STATUS, &fifo);
                            continue;
                        }
                        nrf24_text_packet_t packet;
                        memcpy(&packet, payload, sizeof(packet));
                        store_solar_text_packet(&packet);
                    } else if (is_printable_payload(payload, payload_width)) {
                        char text[NRF24_PAYLOAD_SIZE + 1] = {0};
                        memcpy(text, payload, payload_width);
                        text[payload_width] = '\0';
                        ESP_LOGI(TAG, "RX TEXT: %s", text);
                    } else {
                        int64_t now_us = esp_timer_get_time();
                        if ((now_us - s_last_drop_log_time_us) >= 2000000LL) {
                            ESP_LOGW(TAG, "Dropped packet type=0x%02X expected charger=0x%02X solar=0x%02X/0x%02X",
                                     payload[0],
                                     NRF24_PACKET_TYPE_CHARGER,
                                     NRF24_PACKET_TYPE_SOLAR_PANEL,
                                     NRF24_PACKET_TYPE_SOLAR_PV_TEXT);
                            s_last_drop_log_time_us = now_us;
                        }
                    }
                }

                clear_status();
                read_reg(REG_FIFO_STATUS, &fifo);
            }

            if (status & (STATUS_RX_DR | STATUS_TX_DS | STATUS_MAX_RT)) {
                clear_status();
            }
        }

        int64_t now_us = esp_timer_get_time();
        if ((now_us - last_diag_time_us) >= 5000000LL) {
            uint32_t charger_count = 0;
            uint32_t solar_count = 0;

            portENTER_CRITICAL(&s_lock);
            charger_count = s_packet_count;
            solar_count = s_solar_packet_count;
            portEXIT_CRITICAL(&s_lock);

            ESP_LOGI(TAG,
                     "Listen heartbeat STATUS=0x%02X FIFO=0x%02X charger=%lu solar=%lu",
                     status,
                     fifo,
                     (unsigned long)charger_count,
                     (unsigned long)solar_count);
            last_diag_time_us = now_us;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

esp_err_t nrf24_receiver_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(nrf24_radio_init(), TAG, "radio init failed");

    if (xTaskCreate(nrf24_rx_task, "nrf24_rx", 4096, NULL, 5, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    s_initialized = true;
    return ESP_OK;
}

esp_err_t nrf24_receiver_get_snapshot(nrf24_receiver_snapshot_t *snapshot)
{
    if (snapshot == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(snapshot, 0, sizeof(*snapshot));

    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    int64_t now_us = esp_timer_get_time();
    int64_t last_packet_time_us = 0;
    int64_t last_solar_environment_time_us = 0;
    int64_t last_solar_pv_time_us = 0;
    bool has_data = false;
    bool has_solar_environment = false;
    bool has_solar_pv = false;

    portENTER_CRITICAL(&s_lock);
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
    last_packet_time_us = s_last_packet_time_us;
    last_solar_environment_time_us = s_last_solar_environment_time_us;
    last_solar_pv_time_us = s_last_solar_pv_time_us;
    has_data = s_has_data;
    has_solar_environment = s_has_solar_environment;
    has_solar_pv = s_has_solar_pv;
    portEXIT_CRITICAL(&s_lock);

    snapshot->has_data = has_data && ((now_us - last_packet_time_us) <= NRF_PACKET_TIMEOUT_US);
    snapshot->age_ms = has_data ? (uint32_t)((now_us - last_packet_time_us) / 1000) : 0;
    snapshot->has_solar_environment =
        has_solar_environment && ((now_us - last_solar_environment_time_us) <= NRF_PACKET_TIMEOUT_US);
    snapshot->has_solar_pv =
        has_solar_pv && ((now_us - last_solar_pv_time_us) <= NRF_PACKET_TIMEOUT_US);
    snapshot->solar_age_ms = has_solar_pv ? (uint32_t)((now_us - last_solar_pv_time_us) / 1000) : 0;

    return ESP_OK;
}
