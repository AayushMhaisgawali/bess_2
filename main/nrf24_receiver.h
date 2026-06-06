#ifndef NRF24_RECEIVER_H
#define NRF24_RECEIVER_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#define NRF24_PACKET_TYPE_CHARGER 0x21
#define NRF24_PACKET_TYPE_SOLAR_PANEL 0x01
#define NRF24_PACKET_TYPE_SOLAR_PV_TEXT 0x02
#define NRF24_FLAG_PT1000_VALID (1U << 0)
#define NRF24_FLAG_SHT30_VALID (1U << 1)
#define NRF24_FLAG_MIC_VALID (1U << 2)
#define NRF24_FLAG_CURRENT_VALID (1U << 3)
#define NRF24_FLAG_ALGORITHM_VALID (1U << 4)
#define NRF24_FLAG_THERMAL_READY (1U << 5)

#define NRF24_LABELED_TEXT_SIZE 29
#define NRF24_TOTAL_CHARGER_PACKETS 13
#define NRF24_TOTAL_SOLAR_PACKETS 12

typedef struct __attribute__((packed)) {
    uint8_t type;
    uint8_t flags;
    uint16_t sequence;
    int16_t pt1000_temp_x100;
    int16_t sht30_temp_x100;
    uint16_t sht30_humidity_x100;
    uint16_t mic_hz_x10;
    uint16_t current_ma;
    uint16_t current_raw_ma;
    uint32_t power_est_x100;
    uint16_t current_adc_mv;
    uint16_t current_bias_mv;
    uint16_t current_adc_rms_uv;
    uint16_t current_signal_rms_uv;
    uint16_t p_loss_x100;
    int16_t pred_temp_x100;
} nrf24_charger_packet_t;

typedef struct __attribute__((packed)) {
    uint8_t type;
    uint8_t sequence;
    uint8_t total_packets;
    char text[NRF24_LABELED_TEXT_SIZE];
} nrf24_text_packet_t;

typedef struct __attribute__((packed)) {
    uint8_t type;
    uint16_t sequence;
    uint8_t panel_index;
    uint8_t flags;
    int16_t measured_temp_x100;
    int16_t predicted_temp_x100;
    int16_t delta_temp_x100;
    int16_t dust_index_x100;
    int32_t panel_power_x100;
    int16_t sht30_temp_x100;
    uint16_t sht30_humidity_x100;
    uint16_t irradiance_x10;
    uint8_t reserved[9];
} nrf24_solar_panel_packet_t;

#define NRF24_PAYLOAD_SIZE ((uint8_t)sizeof(nrf24_charger_packet_t))

_Static_assert(sizeof(nrf24_charger_packet_t) == 32, "NRF24 payload must be 32 bytes");
_Static_assert(sizeof(nrf24_text_packet_t) == 32, "NRF24 text payload must be 32 bytes");
_Static_assert(sizeof(nrf24_solar_panel_packet_t) == 32, "NRF24 solar packet must be 32 bytes");

typedef struct {
    bool present;
    uint8_t sequence;
    char text[NRF24_LABELED_TEXT_SIZE];
} nrf24_labeled_entry_t;

typedef struct {
    bool has_data;
    uint32_t packet_count;
    uint8_t expected_packets;
    uint32_t age_ms;
    uint16_t sender_sequence;
    uint8_t flags;
    nrf24_labeled_entry_t entries[NRF24_TOTAL_CHARGER_PACKETS];
    bool has_solar_environment;
    nrf24_labeled_entry_t solar_environment;
    bool has_solar_pv;
    uint32_t solar_packet_count;
    uint8_t solar_expected_packets;
    uint32_t solar_age_ms;
    nrf24_labeled_entry_t solar_entries[NRF24_TOTAL_SOLAR_PACKETS];
    float solar_measured_temp_c[NRF24_TOTAL_SOLAR_PACKETS];
    float solar_predicted_temp_c[NRF24_TOTAL_SOLAR_PACKETS];
    float solar_delta_temp_c[NRF24_TOTAL_SOLAR_PACKETS];
    float solar_dust_index_percent[NRF24_TOTAL_SOLAR_PACKETS];
    float solar_panel_power_w[NRF24_TOTAL_SOLAR_PACKETS];
    uint8_t solar_panel_fault[NRF24_TOTAL_SOLAR_PACKETS];
    float solar_ambient_temp_c;
    float solar_humidity_percent;
    float solar_irradiance_wm2;
    float solar_p_out_w;
} nrf24_receiver_snapshot_t;

esp_err_t nrf24_receiver_init(void);
esp_err_t nrf24_receiver_get_snapshot(nrf24_receiver_snapshot_t *snapshot);

#endif
