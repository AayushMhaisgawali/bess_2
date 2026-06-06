#include "battery_thermal_model.h"

#include <math.h>
#include <string.h>

#include "model_weights.h"

#define MODEL_INPUT_MIN      0.0f
#define MODEL_INPUT_MAX      180.409091f
#define MODEL_OUTPUT_MIN     0.0f
#define MODEL_OUTPUT_MAX     17.372724f
#define MODEL_HIDDEN1        64
#define MODEL_HIDDEN2        32
#define MODEL_EMA_ALPHA      0.004f
#define MODEL_ERROR_LIMIT_C  0.503435f

static float s_windows[BATTERY_THERMAL_NUM_BATTERIES][BATTERY_THERMAL_WINDOW_SIZE];
static uint16_t s_window_counts[BATTERY_THERMAL_NUM_BATTERIES];
static float s_ema_errors[BATTERY_THERMAL_NUM_BATTERIES];

static float clamp_float(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static float relu(float value)
{
    return (value > 0.0f) ? value : 0.0f;
}

static float scale_p_loss(float p_loss_w)
{
    return clamp_float((p_loss_w - MODEL_INPUT_MIN) / (MODEL_INPUT_MAX - MODEL_INPUT_MIN), 0.0f, 1.0f);
}

static float unscale_temperature(float scaled_temperature)
{
    return (scaled_temperature * (MODEL_OUTPUT_MAX - MODEL_OUTPUT_MIN)) + MODEL_OUTPUT_MIN;
}

static float predict_temperature_rise(const float window[BATTERY_THERMAL_WINDOW_SIZE])
{
    float hidden1[MODEL_HIDDEN1];
    float hidden2[MODEL_HIDDEN2];

    for (int i = 0; i < MODEL_HIDDEN1; i++) {
        float sum = b1[i];
        for (int j = 0; j < BATTERY_THERMAL_WINDOW_SIZE; j++) {
            sum += window[j] * W1[(j * MODEL_HIDDEN1) + i];
        }
        hidden1[i] = relu(sum);
    }

    for (int i = 0; i < MODEL_HIDDEN2; i++) {
        float sum = b2[i];
        for (int j = 0; j < MODEL_HIDDEN1; j++) {
            sum += hidden1[j] * W2[(j * MODEL_HIDDEN2) + i];
        }
        hidden2[i] = relu(sum);
    }

    float scaled_output = 0.0f;
    for (int i = 0; i < MODEL_HIDDEN2; i++) {
        scaled_output += hidden2[i] * W3[i];
    }

    return unscale_temperature(scaled_output);
}

void battery_thermal_model_init(void)
{
    memset(s_windows, 0, sizeof(s_windows));
    memset(s_window_counts, 0, sizeof(s_window_counts));
    memset(s_ema_errors, 0, sizeof(s_ema_errors));
}

void battery_thermal_model_update(float pack_current_a,
                                  float ambient_temperature_c,
                                  const float ds18b20_temperatures[BATTERY_THERMAL_NUM_BATTERIES],
                                  int ds18b20_sensor_count,
                                  battery_thermal_result_t results[BATTERY_THERMAL_NUM_BATTERIES])
{
    const float abs_pack_current_a = fabsf(pack_current_a);
    const float battery_current_a = abs_pack_current_a / 2.0f;
    const float p_loss_w = 0.00075f * abs_pack_current_a * abs_pack_current_a;
    const float scaled_p_loss = scale_p_loss(p_loss_w);

    for (int battery = 0; battery < BATTERY_THERMAL_NUM_BATTERIES; battery++) {
        memmove(&s_windows[battery][0],
                &s_windows[battery][1],
                sizeof(float) * (BATTERY_THERMAL_WINDOW_SIZE - 1));
        s_windows[battery][BATTERY_THERMAL_WINDOW_SIZE - 1] = scaled_p_loss;

        if (s_window_counts[battery] < BATTERY_THERMAL_WINDOW_SIZE) {
            s_window_counts[battery]++;
        }

        battery_thermal_result_t result = {
            .prediction_ready = (s_window_counts[battery] >= BATTERY_THERMAL_WINDOW_SIZE),
            .has_real_temperature = (battery < ds18b20_sensor_count),
            .anomaly = false,
            .window_count = s_window_counts[battery],
            .pack_current_a = pack_current_a,
            .battery_current_a = battery_current_a,
            .p_loss_w = p_loss_w,
            .ambient_temperature_c = ambient_temperature_c,
            .predicted_delta_t_c = 0.0f,
            .predicted_temperature_c = ambient_temperature_c,
            .ds18b20_temperature_c = 0.0f,
            .prediction_error_c = 0.0f,
            .ema_error_c = s_ema_errors[battery],
        };

        if (result.prediction_ready) {
            result.predicted_delta_t_c = predict_temperature_rise(s_windows[battery]);
            result.predicted_temperature_c = ambient_temperature_c + result.predicted_delta_t_c;
        }

        if (result.has_real_temperature) {
            result.ds18b20_temperature_c = ds18b20_temperatures[battery];

            if (result.prediction_ready) {
                result.prediction_error_c = fabsf(result.ds18b20_temperature_c - result.predicted_temperature_c);
                s_ema_errors[battery] = (MODEL_EMA_ALPHA * result.prediction_error_c) +
                                        ((1.0f - MODEL_EMA_ALPHA) * s_ema_errors[battery]);
                result.ema_error_c = s_ema_errors[battery];
                result.anomaly = (result.ema_error_c > MODEL_ERROR_LIMIT_C);
            }
        }

        results[battery] = result;
    }
}
