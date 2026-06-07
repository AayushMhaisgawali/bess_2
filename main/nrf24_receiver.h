#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#define NRF24_TOTAL_CHARGER_PACKETS 13
#define NRF24_TOTAL_SOLAR_PACKETS 12
#define NRF24_TEXT_MAX_LEN 32

typedef struct {
    bool present;
    uint8_t sequence;
    char text[NRF24_TEXT_MAX_LEN];
} nrf24_labeled_entry_t;

typedef struct {
    bool has_data;
    uint32_t packet_count;
    uint32_t age_ms;
    uint8_t expected_packets;
    uint32_t total_rx_packets;
    uint32_t unknown_packet_count;
    uint8_t last_packet_type;
    uint8_t radio_status;
    nrf24_labeled_entry_t entries[NRF24_TOTAL_CHARGER_PACKETS];

    bool has_solar_environment;
    nrf24_labeled_entry_t solar_environment;
    bool has_solar_pv;
    uint32_t solar_packet_count;
    uint32_t solar_age_ms;
    uint8_t solar_expected_packets;
    nrf24_labeled_entry_t solar_entries[NRF24_TOTAL_SOLAR_PACKETS];
    float solar_ambient_temp_c;
    float solar_humidity_percent;
    float solar_irradiance_wm2;
    float solar_p_out_w;
    float solar_measured_temp_c[NRF24_TOTAL_SOLAR_PACKETS];
    float solar_predicted_temp_c[NRF24_TOTAL_SOLAR_PACKETS];
    float solar_delta_temp_c[NRF24_TOTAL_SOLAR_PACKETS];
    float solar_dust_index_percent[NRF24_TOTAL_SOLAR_PACKETS];
    float solar_panel_power_w[NRF24_TOTAL_SOLAR_PACKETS];
    bool solar_panel_fault[NRF24_TOTAL_SOLAR_PACKETS];
} nrf24_receiver_snapshot_t;

esp_err_t nrf24_receiver_init(void);
esp_err_t nrf24_receiver_get_snapshot(nrf24_receiver_snapshot_t *snapshot);
