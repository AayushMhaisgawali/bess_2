#ifndef BATTERY_THERMAL_MODEL_H
#define BATTERY_THERMAL_MODEL_H

#include <stdbool.h>
#include <stdint.h>

#define BATTERY_THERMAL_NUM_BATTERIES 8
#define BATTERY_THERMAL_WINDOW_SIZE   84

typedef struct {
    bool prediction_ready;
    bool has_real_temperature;
    bool anomaly;
    uint16_t window_count;
    float pack_current_a;
    float battery_current_a;
    float p_loss_w;
    float ambient_temperature_c;
    float predicted_delta_t_c;
    float predicted_temperature_c;
    float ds18b20_temperature_c;
    float prediction_error_c;
    float ema_error_c;
} battery_thermal_result_t;

void battery_thermal_model_init(void);
void battery_thermal_model_update(float pack_current_a,
                                  float ambient_temperature_c,
                                  const float ds18b20_temperatures[BATTERY_THERMAL_NUM_BATTERIES],
                                  int ds18b20_sensor_count,
                                  battery_thermal_result_t results[BATTERY_THERMAL_NUM_BATTERIES]);

#endif
