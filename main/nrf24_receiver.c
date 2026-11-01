#include "nrf24_receiver.h"

#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define NRF_CE_GPIO 45
#define NRF_CSN_GPIO 48
#define NRF_SCK_GPIO 39
#define NRF_MOSI_GPIO 40
#define NRF_MISO_GPIO 41

#define NRF_CHANNEL 110
#define NRF_PAYLOAD_LEN 32
#define NRF_SPI_CLOCK_HZ (500 * 1000)
#define NRF_RF_SETUP_250KBPS_REDUCED_PA 0x22
#define NRF_SETUP_RETR_LONG_DELAY_MAX_RETRY 0xFF
#define CHARGER_OFFLINE_TIMEOUT_US (3000LL * 1000LL)
#define SOLAR_OFFLINE_TIMEOUT_US (3000LL * 1000LL)

#define CMD_R_REGISTER 0x00
#define CMD_W_REGISTER 0x20
#define CMD_R_RX_PAYLOAD 0x61
#define CMD_FLUSH_RX 0xE2
#define CMD_NOP 0xFF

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
#define REG_RX_ADDR_P2 0x0C
#define REG_RX_PW_P0 0x11
#define REG_RX_PW_P1 0x12
#define REG_FIFO_STATUS 0x17
#define REG_DYNPD 0x1C
#define REG_FEATURE 0x1D

#define STATUS_RX_DR BIT(6)
#define STATUS_TX_DS BIT(5)
#define STATUS_MAX_RT BIT(4)
#define STATUS_RX_P_NO_MASK 0x0E
#define FIFO_RX_EMPTY BIT(0)

#define PACKET_TYPE_CHARGER 0x21
#define PACKET_TYPE_CHARGER_LEGACY_VALUE 0xC1
#define PACKET_TYPE_SOLAR_PANEL 0x51

typedef struct __attribute__((packed)) {
    uint8_t type;
    uint8_t flags;
    uint16_t sequence;
    int16_t pt1000_temp_x100;
    int16_t sht30_temp_x100;
    uint16_t sht30_humidity_x100;
    uint16_t mic_hz_x10;
    int16_t current_ma;
    int16_t current_raw_ma;
    int32_t power_est_x100;
    uint16_t current_adc_mv;
    uint16_t current_bias_mv;
    uint16_t current_adc_rms_uv;
    uint16_t current_signal_rms_uv;
    int16_t p_loss_x100;
    int16_t pred_temp_x100;
} charger_packet_t;

typedef struct __attribute__((packed)) {
    uint8_t type;
    uint8_t sequence;
    uint8_t flags;
    uint16_t set_id;
    int32_t value_milli;
    uint8_t expected_packets;
    uint8_t reserved[6];
} charger_legacy_value_packet_t;

typedef struct __attribute__((packed)) {
    uint8_t type;
    uint8_t panel_index;
    uint16_t sequence;
    uint8_t flags;
    int16_t measured_temp_x100;
    int16_t predicted_temp_x100;
    int16_t delta_temp_x100;
    uint16_t dust_index_x100;
    uint16_t panel_power_x100;
    int16_t sht30_temp_x100;
    uint16_t sht30_humidity_x100;
    uint16_t irradiance_x10;
} solar_packet_t;

_Static_assert(sizeof(charger_packet_t) == NRF_PAYLOAD_LEN, "charger packet must be exactly one NRF24 payload");
_Static_assert(sizeof(solar_packet_t) <= NRF_PAYLOAD_LEN, "solar packet must fit NRF24 payload");

static const char *TAG = "NRF24_RX";
static const uint8_t BESS_ADDR[5] = {'B', 'E', 'S', 'S', '1'};

static spi_device_handle_t s_spi;
static SemaphoreHandle_t s_lock;
static nrf24_receiver_snapshot_t s_snapshot;
static int64_t s_charger_last_us;
static int64_t s_solar_last_us;
static TaskHandle_t s_rx_task;
static bool s_radio_ready;
static uint32_t s_total_rx_packets;
static uint32_t s_unknown_packet_count;
static uint8_t s_last_packet_type;
static uint8_t s_last_status;

static esp_err_t nrf_transfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    spi_transaction_t t = {
        .length = len * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    return spi_device_transmit(s_spi, &t);
}

static uint8_t nrf_read_reg(uint8_t reg)
{
    uint8_t tx[2] = {CMD_R_REGISTER | (reg & 0x1F), CMD_NOP};
    uint8_t rx[2] = {0};
    (void)nrf_transfer(tx, rx, sizeof(tx));
    return rx[1];
}

static void nrf_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {CMD_W_REGISTER | (reg & 0x1F), value};
    (void)nrf_transfer(tx, NULL, sizeof(tx));
}

static void nrf_write_buf(uint8_t reg, const uint8_t *data, size_t len)
{
    uint8_t tx[1 + 5] = {0};
    tx[0] = CMD_W_REGISTER | (reg & 0x1F);
    memcpy(&tx[1], data, len);
    (void)nrf_transfer(tx, NULL, len + 1);
}

static void nrf_command(uint8_t cmd)
{
    uint8_t tx = cmd;
    (void)nrf_transfer(&tx, NULL, 1);
}

static void nrf_read_payload(uint8_t *payload)
{
    uint8_t tx[1 + NRF_PAYLOAD_LEN] = {CMD_R_RX_PAYLOAD};
    uint8_t rx[1 + NRF_PAYLOAD_LEN] = {0};
    (void)nrf_transfer(tx, rx, sizeof(tx));
    memcpy(payload, &rx[1], NRF_PAYLOAD_LEN);
}

static void set_charger_entry(uint8_t sequence, float value)
{
    if (sequence < 1 || sequence > NRF24_TOTAL_CHARGER_PACKETS) {
        return;
    }

    nrf24_labeled_entry_t *entry = &s_snapshot.entries[sequence - 1];
    entry->present = true;
    entry->sequence = sequence;
    snprintf(entry->text, sizeof(entry->text), "%u:%.3f",
             sequence, value);
}

static void store_charger_packet(const charger_packet_t *packet)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    set_charger_entry(1, (float)packet->pt1000_temp_x100 / 100.0f);
    set_charger_entry(2, (float)packet->sht30_temp_x100 / 100.0f);
    set_charger_entry(3, (float)packet->sht30_humidity_x100 / 100.0f);
    set_charger_entry(4, (float)packet->mic_hz_x10 / 10.0f);
    set_charger_entry(5, (float)packet->current_ma / 1000.0f);
    set_charger_entry(6, (float)packet->current_raw_ma / 1000.0f);
    set_charger_entry(7, (float)packet->power_est_x100 / 100.0f);
    set_charger_entry(8, (float)packet->current_adc_mv / 1000.0f);
    set_charger_entry(9, (float)packet->current_bias_mv / 1000.0f);
    set_charger_entry(10, (float)packet->current_adc_rms_uv / 1000000.0f);
    set_charger_entry(11, (float)packet->current_signal_rms_uv / 1000000.0f);
    set_charger_entry(12, (float)packet->p_loss_x100 / 100.0f);
    set_charger_entry(13, (float)packet->pred_temp_x100 / 100.0f);
    s_snapshot.has_data = true;
    s_snapshot.packet_count++;
    s_snapshot.expected_packets = NRF24_TOTAL_CHARGER_PACKETS;
    s_charger_last_us = esp_timer_get_time();
    xSemaphoreGive(s_lock);
}

static void store_charger_legacy_value_packet(const charger_legacy_value_packet_t *packet)
{
    if (packet->sequence < 1 || packet->sequence > NRF24_TOTAL_CHARGER_PACKETS) {
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    set_charger_entry(packet->sequence, (float)packet->value_milli / 1000.0f);
    s_snapshot.has_data = true;
    s_snapshot.packet_count++;
    s_snapshot.expected_packets = packet->expected_packets;
    s_charger_last_us = esp_timer_get_time();
    xSemaphoreGive(s_lock);
}

static void store_solar_packet(const solar_packet_t *packet)
{
    if (packet->panel_index < 1 || packet->panel_index > NRF24_TOTAL_SOLAR_PACKETS) {
        return;
    }

    const int idx = packet->panel_index - 1;
    const float panel_power_w = (float)packet->panel_power_x100 / 100.0f;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    nrf24_labeled_entry_t *entry = &s_snapshot.solar_entries[idx];
    entry->present = true;
    entry->sequence = packet->panel_index;
    snprintf(entry->text, sizeof(entry->text), "%u:%.2f",
             packet->panel_index, panel_power_w);

    s_snapshot.has_solar_pv = true;
    s_snapshot.solar_packet_count++;
    s_snapshot.solar_expected_packets = NRF24_TOTAL_SOLAR_PACKETS;
    s_snapshot.solar_measured_temp_c[idx] = (float)packet->measured_temp_x100 / 100.0f;
    s_snapshot.solar_predicted_temp_c[idx] = (float)packet->predicted_temp_x100 / 100.0f;
    s_snapshot.solar_delta_temp_c[idx] = (float)packet->delta_temp_x100 / 100.0f;
    s_snapshot.solar_dust_index_percent[idx] = (float)packet->dust_index_x100 / 100.0f;
    s_snapshot.solar_panel_power_w[idx] = panel_power_w;
    s_snapshot.solar_panel_fault[idx] = (packet->flags & BIT(0)) != 0;
    s_snapshot.solar_ambient_temp_c = (float)packet->sht30_temp_x100 / 100.0f;
    s_snapshot.solar_humidity_percent = (float)packet->sht30_humidity_x100 / 100.0f;
    s_snapshot.solar_irradiance_wm2 = (float)packet->irradiance_x10 / 10.0f;

    float total_power_w = 0.0f;
    for (int i = 0; i < NRF24_TOTAL_SOLAR_PACKETS; i++) {
        if (s_snapshot.solar_entries[i].present && !s_snapshot.solar_panel_fault[i]) {
            total_power_w += s_snapshot.solar_panel_power_w[i];
        }
    }
    s_snapshot.solar_p_out_w = total_power_w;
    s_snapshot.has_solar_environment = true;
    s_snapshot.solar_environment.present = true;
    s_snapshot.solar_environment.sequence = 0;
    snprintf(s_snapshot.solar_environment.text, sizeof(s_snapshot.solar_environment.text),
             "T=%.2fC H=%.2f%% Irr=%.1fW/m2",
             s_snapshot.solar_ambient_temp_c,
             s_snapshot.solar_humidity_percent,
             s_snapshot.solar_irradiance_wm2);
    s_solar_last_us = esp_timer_get_time();
    xSemaphoreGive(s_lock);
}

static void rx_task(void *arg)
{
    (void)arg;
    uint8_t payload[NRF_PAYLOAD_LEN];

    while (1) {
        uint8_t status = nrf_read_reg(REG_STATUS);
        s_last_status = status;

        while ((nrf_read_reg(REG_FIFO_STATUS) & FIFO_RX_EMPTY) == 0) {
            nrf_read_payload(payload);
            s_total_rx_packets++;
            s_last_packet_type = payload[0];

            if (payload[0] == PACKET_TYPE_CHARGER) {
                charger_packet_t packet;
                memcpy(&packet, payload, sizeof(packet));
                store_charger_packet(&packet);
            } else if (payload[0] == PACKET_TYPE_CHARGER_LEGACY_VALUE) {
                charger_legacy_value_packet_t packet;
                memcpy(&packet, payload, sizeof(packet));
                store_charger_legacy_value_packet(&packet);
            } else if (payload[0] == PACKET_TYPE_SOLAR_PANEL) {
                solar_packet_t packet;
                memcpy(&packet, payload, sizeof(packet));
                store_solar_packet(&packet);
            } else {
                s_unknown_packet_count++;
            }
        }

        if ((status & (STATUS_RX_DR | STATUS_TX_DS | STATUS_MAX_RT)) != 0) {
            nrf_write_reg(REG_STATUS, STATUS_RX_DR | STATUS_TX_DS | STATUS_MAX_RT);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

esp_err_t nrf24_receiver_init(void)
{
    spi_bus_config_t buscfg = {
        .mosi_io_num = NRF_MOSI_GPIO,
        .miso_io_num = NRF_MISO_GPIO,
        .sclk_io_num = NRF_SCK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = NRF_SPI_CLOCK_HZ,
        .mode = 0,
        .spics_io_num = NRF_CSN_GPIO,
        .queue_size = 1,
    };

    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
        if (s_lock == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    memset(&s_snapshot, 0, sizeof(s_snapshot));
    s_snapshot.expected_packets = NRF24_TOTAL_CHARGER_PACKETS;
    s_snapshot.solar_expected_packets = NRF24_TOTAL_SOLAR_PACKETS;
    xSemaphoreGive(s_lock);

    esp_err_t ret = spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_DISABLED);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }
    ret = spi_bus_add_device(SPI2_HOST, &devcfg, &s_spi);
    if (ret != ESP_OK) {
        return ret;
    }

    gpio_config_t ce_cfg = {
        .pin_bit_mask = 1ULL << NRF_CE_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&ce_cfg));
    gpio_set_level(NRF_CE_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(100));

    nrf_write_reg(REG_CONFIG, 0x0C);
    vTaskDelay(pdMS_TO_TICKS(5));
    nrf_write_reg(REG_EN_AA, 0x00);
    nrf_write_reg(REG_EN_RXADDR, 0x01);
    nrf_write_reg(REG_SETUP_AW, 0x03);
    nrf_write_reg(REG_SETUP_RETR, 0x00);
    nrf_write_reg(REG_RF_CH, NRF_CHANNEL);
    nrf_write_reg(REG_RF_SETUP, NRF_RF_SETUP_250KBPS_REDUCED_PA);
    nrf_write_buf(REG_RX_ADDR_P0, BESS_ADDR, sizeof(BESS_ADDR));
    nrf_write_reg(REG_RX_PW_P0, NRF_PAYLOAD_LEN);
    nrf_write_reg(REG_RX_PW_P1, 0);
    nrf_write_reg(REG_FEATURE, 0x00);
    nrf_write_reg(REG_DYNPD, 0x00);
    nrf_write_reg(REG_STATUS, STATUS_RX_DR | STATUS_TX_DS | STATUS_MAX_RT);
    nrf_command(CMD_FLUSH_RX);
    nrf_write_reg(REG_CONFIG, 0x0F);
    vTaskDelay(pdMS_TO_TICKS(5));
    gpio_set_level(NRF_CE_GPIO, 1);

    uint8_t config = nrf_read_reg(REG_CONFIG);
    uint8_t channel = nrf_read_reg(REG_RF_CH);
    uint8_t rf_setup = nrf_read_reg(REG_RF_SETUP);
    if (config == 0x00 || config == 0xFF || (config & 0x0F) != 0x0F ||
        channel != NRF_CHANNEL || rf_setup != NRF_RF_SETUP_250KBPS_REDUCED_PA) {
        ESP_LOGE(TAG, "NRF24 bad readback CONFIG=0x%02X CH=%u RF=0x%02X",
                 config, channel, rf_setup);
        return ESP_FAIL;
    }

    if (s_rx_task == NULL) {
        BaseType_t ok = xTaskCreate(rx_task, "nrf24_rx", 4096, NULL, 8, &s_rx_task);
        if (ok != pdPASS) {
            return ESP_ERR_NO_MEM;
        }
    }

    s_radio_ready = true;
    ESP_LOGI(TAG, "Listening on channel %u at 250kbps, shared address, no ACK, SPI=%uHz",
             NRF_CHANNEL, NRF_SPI_CLOCK_HZ);
    return ESP_OK;
}

esp_err_t nrf24_receiver_get_snapshot(nrf24_receiver_snapshot_t *snapshot)
{
    if (snapshot == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    int64_t now = esp_timer_get_time();
    if (s_lock == NULL || !s_radio_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(20)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    *snapshot = s_snapshot;
    snapshot->age_ms = s_charger_last_us > 0 ? (uint32_t)((now - s_charger_last_us) / 1000) : 0;
    snapshot->solar_age_ms = s_solar_last_us > 0 ? (uint32_t)((now - s_solar_last_us) / 1000) : 0;
    if (s_charger_last_us == 0 || (now - s_charger_last_us) > CHARGER_OFFLINE_TIMEOUT_US) {
        snapshot->has_data = false;
    }
    if (s_solar_last_us == 0 || (now - s_solar_last_us) > SOLAR_OFFLINE_TIMEOUT_US) {
        snapshot->has_solar_environment = false;
        snapshot->has_solar_pv = false;
    }
    snapshot->total_rx_packets = s_total_rx_packets;
    snapshot->unknown_packet_count = s_unknown_packet_count;
    snapshot->last_packet_type = s_last_packet_type;
    snapshot->radio_status = s_last_status;
    xSemaphoreGive(s_lock);

    return ESP_OK;
}
