#include "lora_receiver.h"

#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define LORA_SCK_GPIO 39
#define LORA_MOSI_GPIO 40
#define LORA_MISO_GPIO 41
#define LORA_NSS_GPIO 6
#define LORA_RESET_GPIO 45
#define LORA_DIO0_GPIO 7
#define LORA_SPI_CLOCK_HZ (5 * 1000 * 1000)
#define LORA_PACKET_MAX_LEN 255
#define LORA_FREQUENCY_HZ 433920000UL
#define LORA_MODEM_CONFIG_1 0x78 /* 125 kHz, CR 4/8, explicit header */
#define LORA_MODEM_CONFIG_2 0xB4 /* SF11 and payload CRC */
#define LORA_MODEM_CONFIG_3 0x0C /* AGC and low data-rate optimization enabled */
#define CHARGER_OFFLINE_TIMEOUT_US (60000LL * 1000LL)
#define SOLAR_OFFLINE_TIMEOUT_US (10000LL * 1000LL)

#define REG_FIFO 0x00
#define REG_OP_MODE 0x01
#define REG_FRF_MSB 0x06
#define REG_FRF_MID 0x07
#define REG_FRF_LSB 0x08
#define REG_FIFO_ADDR_PTR 0x0D
#define REG_FIFO_RX_BASE_ADDR 0x0F
#define REG_FIFO_RX_CURRENT_ADDR 0x10
#define REG_IRQ_FLAGS 0x12
#define REG_RX_NB_BYTES 0x13
#define REG_LNA 0x0C
#define REG_PKT_RSSI_VALUE 0x1A
#define REG_MODEM_CONFIG_1 0x1D
#define REG_MODEM_CONFIG_2 0x1E
#define REG_PREAMBLE_MSB 0x20
#define REG_PREAMBLE_LSB 0x21
#define REG_MODEM_CONFIG_3 0x26
#define REG_SYNC_WORD 0x39
#define REG_DIO_MAPPING_1 0x40
#define REG_VERSION 0x42

#define MODE_LONG_RANGE 0x80
#define MODE_SLEEP 0x00
#define MODE_STANDBY 0x01
#define MODE_RX_CONTINUOUS 0x05
#define IRQ_RX_DONE BIT(6)
#define IRQ_PAYLOAD_CRC_ERROR BIT(5)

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

_Static_assert(sizeof(charger_packet_t) == 32, "charger payload format must remain 32 bytes");
_Static_assert(sizeof(solar_packet_t) <= 32, "solar payload format must remain compatible");

static const char *TAG = "LORA_RX";

static spi_device_handle_t s_spi;
static SemaphoreHandle_t s_lock;
static lora_receiver_snapshot_t s_snapshot;
static int64_t s_charger_last_us;
static int64_t s_solar_last_us;
static TaskHandle_t s_rx_task;
static bool s_radio_ready;
static uint32_t s_total_rx_packets;
static uint32_t s_unknown_packet_count;
static uint8_t s_last_packet_type;
static uint8_t s_last_status;

static esp_err_t lora_transfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    spi_transaction_t t = {
        .length = len * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    return spi_device_transmit(s_spi, &t);
}

static uint8_t lora_read_reg(uint8_t reg)
{
    uint8_t tx[2] = {reg & 0x7F, 0};
    uint8_t rx[2] = {0};
    (void)lora_transfer(tx, rx, sizeof(tx));
    return rx[1];
}

static esp_err_t lora_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {reg | 0x80, value};
    return lora_transfer(tx, NULL, sizeof(tx));
}

static esp_err_t lora_set_frequency(uint32_t frequency_hz)
{
    uint64_t frf = ((uint64_t)frequency_hz << 19) / 32000000ULL;
    esp_err_t ret = lora_write_reg(REG_FRF_MSB, (uint8_t)(frf >> 16));
    if (ret == ESP_OK) ret = lora_write_reg(REG_FRF_MID, (uint8_t)(frf >> 8));
    if (ret == ESP_OK) ret = lora_write_reg(REG_FRF_LSB, (uint8_t)frf);
    return ret;
}

static esp_err_t lora_read_fifo(uint8_t *data, size_t len)
{
    uint8_t tx[LORA_PACKET_MAX_LEN + 1] = {REG_FIFO & 0x7F};
    uint8_t rx[LORA_PACKET_MAX_LEN + 1] = {0};
    if (len > LORA_PACKET_MAX_LEN) return ESP_ERR_INVALID_SIZE;
    esp_err_t ret = lora_transfer(tx, rx, len + 1);
    if (ret == ESP_OK) memcpy(data, &rx[1], len);
    return ret;
}

static void set_charger_entry(uint8_t sequence, float value)
{
    if (sequence < 1 || sequence > LORA_TOTAL_CHARGER_PACKETS) {
        return;
    }

    lora_labeled_entry_t *entry = &s_snapshot.entries[sequence - 1];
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
    s_snapshot.expected_packets = LORA_TOTAL_CHARGER_PACKETS;
    s_charger_last_us = esp_timer_get_time();
    xSemaphoreGive(s_lock);
}

static void store_charger_legacy_value_packet(const charger_legacy_value_packet_t *packet)
{
    if (packet->sequence < 1 || packet->sequence > LORA_TOTAL_CHARGER_PACKETS) {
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
    if (packet->panel_index < 1 || packet->panel_index > LORA_TOTAL_SOLAR_PACKETS) {
        return;
    }

    const int idx = packet->panel_index - 1;
    const float panel_power_w = (float)packet->panel_power_x100 / 100.0f;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    lora_labeled_entry_t *entry = &s_snapshot.solar_entries[idx];
    entry->present = true;
    entry->sequence = packet->panel_index;
    snprintf(entry->text, sizeof(entry->text), "%u:%.2f",
             packet->panel_index, panel_power_w);

    s_snapshot.has_solar_pv = true;
    s_snapshot.solar_packet_count++;
    s_snapshot.solar_expected_packets = LORA_TOTAL_SOLAR_PACKETS;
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
    for (int i = 0; i < LORA_TOTAL_SOLAR_PACKETS; i++) {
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
    uint8_t payload[LORA_PACKET_MAX_LEN];
    while (1) {
        if (gpio_get_level(LORA_DIO0_GPIO) != 0) {
            uint8_t irq = lora_read_reg(REG_IRQ_FLAGS);
            s_last_status = irq;
            if ((irq & IRQ_RX_DONE) != 0) {
                if ((irq & IRQ_PAYLOAD_CRC_ERROR) == 0) {
                    uint8_t payload_len = lora_read_reg(REG_RX_NB_BYTES);
                    uint8_t fifo_addr = lora_read_reg(REG_FIFO_RX_CURRENT_ADDR);
                    lora_write_reg(REG_FIFO_ADDR_PTR, fifo_addr);
                    if (payload_len > 0 && lora_read_fifo(payload, payload_len) == ESP_OK) {
                        xSemaphoreTake(s_lock, portMAX_DELAY);
                        s_total_rx_packets++;
                        s_last_packet_type = payload[0];
                        xSemaphoreGive(s_lock);

                        if (payload[0] == PACKET_TYPE_CHARGER && payload_len >= sizeof(charger_packet_t)) {
                            charger_packet_t packet;
                            memcpy(&packet, payload, sizeof(packet));
                            store_charger_packet(&packet);
                        } else if (payload[0] == PACKET_TYPE_CHARGER_LEGACY_VALUE &&
                                   payload_len >= sizeof(charger_legacy_value_packet_t)) {
                            charger_legacy_value_packet_t packet;
                            memcpy(&packet, payload, sizeof(packet));
                            store_charger_legacy_value_packet(&packet);
                        } else if (payload[0] == PACKET_TYPE_SOLAR_PANEL && payload_len >= sizeof(solar_packet_t)) {
                            solar_packet_t packet;
                            memcpy(&packet, payload, sizeof(packet));
                            store_solar_packet(&packet);
                        } else {
                            xSemaphoreTake(s_lock, portMAX_DELAY);
                            s_unknown_packet_count++;
                            xSemaphoreGive(s_lock);
                        }
                        // SX1278 low-frequency band RSSI offset (433 MHz).
                        int rssi = (int)lora_read_reg(REG_PKT_RSSI_VALUE) - 164;
                        ESP_LOGI(TAG, "RX %u bytes, type=0x%02X, RSSI=%d dBm",
                                 payload_len, payload[0], rssi);
                    }
                } else {
                    ESP_LOGW(TAG, "Dropped packet with CRC error");
                }
            }
            lora_write_reg(REG_IRQ_FLAGS, 0xFF);
        }
        // The FreeRTOS tick is 100 Hz, so pdMS_TO_TICKS(2) becomes zero and
        // keeps the priority-8 receiver task from ever yielding to IDLE0.
        vTaskDelay(1);
    }
}

esp_err_t lora_receiver_init(void)
{
    spi_bus_config_t buscfg = {
        .mosi_io_num = LORA_MOSI_GPIO,
        .miso_io_num = LORA_MISO_GPIO,
        .sclk_io_num = LORA_SCK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LORA_PACKET_MAX_LEN + 1,
    };
    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = LORA_SPI_CLOCK_HZ,
        .mode = 0,
        .spics_io_num = LORA_NSS_GPIO,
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
    s_snapshot.expected_packets = LORA_TOTAL_CHARGER_PACKETS;
    s_snapshot.solar_expected_packets = LORA_TOTAL_SOLAR_PACKETS;
    xSemaphoreGive(s_lock);

    esp_err_t ret = spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_DISABLED);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }
    ret = spi_bus_add_device(SPI2_HOST, &devcfg, &s_spi);
    if (ret != ESP_OK) {
        return ret;
    }

    gpio_config_t reset_cfg = {
        .pin_bit_mask = 1ULL << LORA_RESET_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    ret = gpio_config(&reset_cfg);
    if (ret != ESP_OK) return ret;
    gpio_config_t dio_cfg = {
        .pin_bit_mask = 1ULL << LORA_DIO0_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ret = gpio_config(&dio_cfg);
    if (ret != ESP_OK) return ret;

    gpio_set_level(LORA_RESET_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(LORA_RESET_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    uint8_t version = lora_read_reg(REG_VERSION);
    if (version != 0x12) {
        ESP_LOGE(TAG, "SX1278 not detected (RegVersion=0x%02X)", version);
        return ESP_FAIL;
    }

    ret = lora_write_reg(REG_OP_MODE, MODE_LONG_RANGE | MODE_SLEEP);
    if (ret == ESP_OK) ret = lora_write_reg(REG_OP_MODE, MODE_LONG_RANGE | MODE_STANDBY);
    if (ret == ESP_OK) ret = lora_set_frequency(LORA_FREQUENCY_HZ);
    if (ret == ESP_OK) ret = lora_write_reg(REG_FIFO_RX_BASE_ADDR, 0x00);
    if (ret == ESP_OK) ret = lora_write_reg(REG_LNA, 0x23);
    if (ret == ESP_OK) ret = lora_write_reg(REG_MODEM_CONFIG_1, LORA_MODEM_CONFIG_1);
    if (ret == ESP_OK) ret = lora_write_reg(REG_MODEM_CONFIG_2, LORA_MODEM_CONFIG_2);
    if (ret == ESP_OK) ret = lora_write_reg(REG_MODEM_CONFIG_3, LORA_MODEM_CONFIG_3);
    if (ret == ESP_OK) ret = lora_write_reg(REG_PREAMBLE_MSB, 0x00);
    if (ret == ESP_OK) ret = lora_write_reg(REG_PREAMBLE_LSB, 0x08);
    if (ret == ESP_OK) ret = lora_write_reg(REG_SYNC_WORD, 0x12);
    if (ret == ESP_OK) ret = lora_write_reg(REG_DIO_MAPPING_1, 0x00);
    if (ret == ESP_OK) ret = lora_write_reg(REG_IRQ_FLAGS, 0xFF);
    if (ret == ESP_OK) ret = lora_write_reg(REG_OP_MODE, MODE_LONG_RANGE | MODE_RX_CONTINUOUS);
    if (ret != ESP_OK) return ret;

    if (s_rx_task == NULL) {
        BaseType_t ok = xTaskCreate(rx_task, "lora_rx", 4096, NULL, 8, &s_rx_task);
        if (ok != pdPASS) {
            return ESP_ERR_NO_MEM;
        }
    }

    s_radio_ready = true;
    ESP_LOGI(TAG, "Listening at %lu Hz, SF11/BW125/CR4-8, SPI=%uHz",
             (unsigned long)LORA_FREQUENCY_HZ, LORA_SPI_CLOCK_HZ);
    return ESP_OK;
}

esp_err_t lora_receiver_get_snapshot(lora_receiver_snapshot_t *snapshot)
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
