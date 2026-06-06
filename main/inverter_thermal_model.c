#include "inverter_thermal_model.h"

#include <math.h>
#include <string.h>

/*
 * The inverter weights use the same symbol names as the battery model
 * (W1, b1, etc.), so rename them while including the header.
 */
#define W1 inverter_W1
#define b1 inverter_b1
#define W2 inverter_W2
#define b2 inverter_b2
#define W3 inverter_W3
#define b3 inverter_b3
#include "inverter_model_weights.h"
#undef W1
#undef b1
#undef W2
#undef b2
#undef W3
#undef b3

#define INVERTER_INPUT_MIN_W       70.000000f
#define INVERTER_INPUT_MAX_W       214.585000f
#define INVERTER_OUTPUT_MIN_C      0.000000f
#define INVERTER_OUTPUT_MAX_C      23.576265f
#define INVERTER_HIDDEN1           128
#define INVERTER_HIDDEN2           64
#define INVERTER_EMA_ALPHA         0.004f
#define INVERTER_ERROR_LIMIT_C     0.209867f

static float s_window[INVERTER_THERMAL_WINDOW_SIZE];
static uint16_t s_window_count;
static float s_ema_error;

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
    return clamp_float((p_loss_w - INVERTER_INPUT_MIN_W) /
                           (INVERTER_INPUT_MAX_W - INVERTER_INPUT_MIN_W),
                       0.0f,
                       1.0f);
}

static float unscale_delta_t(float scaled_delta_t)
{
    return (scaled_delta_t * (INVERTER_OUTPUT_MAX_C - INVERTER_OUTPUT_MIN_C)) +
           INVERTER_OUTPUT_MIN_C;
}

static float predict_delta_t(const float window[INVERTER_THERMAL_WINDOW_SIZE])
{
    float hidden1[INVERTER_HIDDEN1];
    float hidden2[INVERTER_HIDDEN2];

    for (int i = 0; i < INVERTER_HIDDEN1; i++) {
        float sum = inverter_b1[i];
        for (int j = 0; j < INVERTER_THERMAL_WINDOW_SIZE; j++) {
            sum += window[j] * inverter_W1[(i * INVERTER_THERMAL_WINDOW_SIZE) + j];
        }
        hidden1[i] = relu(sum);
    }

    for (int i = 0; i < INVERTER_HIDDEN2; i++) {
        float sum = inverter_b2[i];
        for (int j = 0; j < INVERTER_HIDDEN1; j++) {
            sum += hidden1[j] * inverter_W2[(i * INVERTER_HIDDEN1) + j];
        }
        hidden2[i] = relu(sum);
    }

    float scaled_output = inverter_b3[0];
    for (int i = 0; i < INVERTER_HIDDEN2; i++) {
        scaled_output += hidden2[i] * inverter_W3[i];
    }

    return unscale_delta_t(scaled_output);
}

void inverter_thermal_model_init(void)
{
    memset(s_window, 0, sizeof(s_window));
    s_window_count = 0;
    s_ema_error = 0.0f;
}

inverter_thermal_result_t inverter_thermal_model_update(float p_loss_w,
                                                        float ambient_temperature_c,
                                                        float pt1000_temperature_c,
                                                        bool has_pt1000_temperature)
{
    memmove(&s_window[0], &s_window[1], sizeof(float) * (INVERTER_THERMAL_WINDOW_SIZE - 1));
    s_window[INVERTER_THERMAL_WINDOW_SIZE - 1] = scale_p_loss(p_loss_w);

    if (s_window_count < INVERTER_THERMAL_WINDOW_SIZE) {
        s_window_count++;
    }

    inverter_thermal_result_t result = {
        .prediction_ready = (s_window_count >= INVERTER_THERMAL_WINDOW_SIZE),
        .has_real_temperature = has_pt1000_temperature,
        .anomaly = false,
        .window_count = s_window_count,
        .p_loss_w = p_loss_w,
        .ambient_temperature_c = ambient_temperature_c,
        .predicted_delta_t_c = 0.0f,
        .predicted_temperature_c = ambient_temperature_c,
        .pt1000_temperature_c = pt1000_temperature_c,
        .prediction_error_c = 0.0f,
        .ema_error_c = s_ema_error,
    };

    if (result.prediction_ready) {
        result.predicted_delta_t_c = predict_delta_t(s_window);
        result.predicted_temperature_c = fabsf(ambient_temperature_c + result.predicted_delta_t_c);
    }

    if (result.prediction_ready && result.has_real_temperature) {
        result.prediction_error_c = fabsf(result.pt1000_temperature_c - result.predicted_temperature_c);
        s_ema_error = (INVERTER_EMA_ALPHA * result.prediction_error_c) +
                      ((1.0f - INVERTER_EMA_ALPHA) * s_ema_error);
        result.ema_error_c = s_ema_error;
        result.anomaly = (result.ema_error_c > INVERTER_ERROR_LIMIT_C);
    }

    return result;
}
