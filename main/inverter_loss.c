#include "inverter_loss.h"

#include <math.h>

#define BATTERY_NOMINAL_PACK_VOLTAGE 48.0f
#define BATTERY_CURRENT_NEAR_ZERO_A  0.5f

static float positive_loss(float p_loss_w)
{
    return (p_loss_w > 0.0f) ? p_loss_w : 0.0f;
}

inverter_loss_result_t inverter_loss_calculate(float battery_current_a,
                                               bool has_charger_input_power,
                                               float charger_input_power_w,
                                               bool has_solar_power,
                                               float solar_power_w)
{
    const float battery_power_w = fabsf(BATTERY_NOMINAL_PACK_VOLTAGE * battery_current_a);
    inverter_loss_result_t result = {
        .valid = false,
        .mode = INVERTER_LOSS_CASE_UNKNOWN,
        .battery_current_a = battery_current_a,
        .battery_power_w = battery_power_w,
        .charger_input_power_w = charger_input_power_w,
        .solar_power_w = solar_power_w,
        .p_loss_w = 0.0f,
    };

    if (battery_current_a > BATTERY_CURRENT_NEAR_ZERO_A) {
        if (!has_charger_input_power) {
            return result;
        }

        result.mode = INVERTER_LOSS_CASE_BATTERY_TO_CHARGER;
        result.p_loss_w = positive_loss(battery_power_w - charger_input_power_w);
        result.valid = true;
        return result;
    }

    if (battery_current_a < -BATTERY_CURRENT_NEAR_ZERO_A) {
        if (!has_solar_power) {
            return result;
        }

        result.mode = INVERTER_LOSS_CASE_SOLAR_TO_BATTERY;
        result.p_loss_w = positive_loss(solar_power_w - battery_power_w);
        result.valid = true;
        return result;
    }

    if (!has_solar_power || !has_charger_input_power) {
        return result;
    }

    result.mode = INVERTER_LOSS_CASE_SOLAR_TO_EV;
    result.p_loss_w = positive_loss(solar_power_w - charger_input_power_w);
    result.valid = true;
    return result;
}

const char *inverter_loss_mode_text(inverter_loss_case_t mode)
{
    switch (mode) {
    case INVERTER_LOSS_CASE_BATTERY_TO_CHARGER:
        return "Case 1: Battery -> Charger";
    case INVERTER_LOSS_CASE_SOLAR_TO_EV:
        return "Case 2: Solar -> EV";
    case INVERTER_LOSS_CASE_SOLAR_TO_BATTERY:
        return "Case 3: Solar -> Battery";
    default:
        return "Unknown";
    }
}
