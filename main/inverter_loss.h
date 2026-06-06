#ifndef INVERTER_LOSS_H
#define INVERTER_LOSS_H

#include <stdbool.h>

typedef enum {
    INVERTER_LOSS_CASE_UNKNOWN = 0,
    INVERTER_LOSS_CASE_BATTERY_TO_CHARGER,
    INVERTER_LOSS_CASE_SOLAR_TO_EV,
    INVERTER_LOSS_CASE_SOLAR_TO_BATTERY,
} inverter_loss_case_t;

typedef struct {
    bool valid;
    inverter_loss_case_t mode;
    float battery_current_a;
    float battery_power_w;
    float charger_input_power_w;
    float solar_power_w;
    float p_loss_w;
} inverter_loss_result_t;

inverter_loss_result_t inverter_loss_calculate(float battery_current_a,
                                               bool has_charger_input_power,
                                               float charger_input_power_w,
                                               bool has_solar_power,
                                               float solar_power_w);

const char *inverter_loss_mode_text(inverter_loss_case_t mode);

#endif
