#ifndef INVERTER_THERMAL_MODEL_H
#define INVERTER_THERMAL_MODEL_H

#include <stdbool.h>
#include <stdint.h>

#define INVERTER_THERMAL_WINDOW_SIZE 99

typedef struct {
    bool prediction_ready;
    bool has_real_temperature;
    bool anomaly;
    uint16_t window_count;
    float p_loss_w;
    float ambient_temperature_c;
    float predicted_delta_t_c;
    float predicted_temperature_c;
    float pt1000_temperature_c;
    float prediction_error_c;
    float ema_error_c;
} inverter_thermal_result_t;

void inverter_thermal_model_init(void);
inverter_thermal_result_t inverter_thermal_model_update(float p_loss_w,
                                                        float ambient_temperature_c,
                                                        float pt1000_temperature_c,
                                                        bool has_pt1000_temperature);

#endif
