#include "inmp441_fft.h"

#include <math.h>

#include "driver/i2s_std.h"
#include "esp_check.h"
#include "esp_dsp.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define TAG "MIC_FFT"

#define MIC_WS_PIN  1
#define MIC_SCK_PIN 2
#define MIC_SD_PIN  21

#define SAMPLE_RATE        16000
#define FFT_SIZE           1024
#define ADC_MAX_VALUE      8388608.0f

#define EMA_ALPHA_FREQ     0.15f
#define EMA_ALPHA_DB       0.20f

#define NOISE_DB_THRESHOLD -90.0f
#define FFT_MAG_THRESHOLD  2.0f

static __attribute__((aligned(16))) float fft_buf[FFT_SIZE * 2];
static __attribute__((aligned(16))) float window[FFT_SIZE];
static int32_t raw_buf[FFT_SIZE];

static i2s_chan_handle_t rx_chan = NULL;
static float s_latest_freq = 0.0f;
static float s_latest_db = -120.0f;
static bool s_has_latest_freq = false;
static bool s_has_latest_sample = false;
static SemaphoreHandle_t s_i2s_mutex = NULL;
static bool s_i2s_enabled = false;

static void i2s_init(void)
{
    i2s_chan_config_t chan_cfg =
        I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);

    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, NULL, &rx_chan));

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
        .slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_32BIT,
            I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = MIC_SCK_PIN,
            .ws = MIC_WS_PIN,
            .dout = I2S_GPIO_UNUSED,
            .din = MIC_SD_PIN,
        },
    };

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_chan, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(rx_chan));
    s_i2s_enabled = true;

    ESP_LOGI(TAG, "I2S Initialized");
}

static int mic_read(void)
{
    size_t bytes = 0;

    if (i2s_channel_read(rx_chan, raw_buf, sizeof(raw_buf), &bytes, portMAX_DELAY) != ESP_OK) {
        return -1;
    }

    int n = (int)(bytes / sizeof(int32_t));
    for (int i = 0; i < n; ++i) {
        raw_buf[i] >>= 8;
    }

    return n;
}

static void build_window(void)
{
    for (int i = 0; i < FFT_SIZE; ++i) {
        window[i] = 0.5f * (1.0f - cosf(2.0f * (float)M_PI * i / (FFT_SIZE - 1)));
    }
}

static void load_fft(void)
{
    for (int i = 0; i < FFT_SIZE; ++i) {
        float v = (float)raw_buf[i] / ADC_MAX_VALUE;
        v *= 1.5f;
        fft_buf[2 * i] = v * window[i];
        fft_buf[2 * i + 1] = 0.0f;
    }
}

static float get_db(void)
{
    double sum = 0.0;

    for (int i = 0; i < FFT_SIZE; ++i) {
        double v = (double)raw_buf[i] / ADC_MAX_VALUE;
        sum += v * v;
    }

    double rms = sqrt(sum / FFT_SIZE);
    if (rms < 1e-10) {
        return -120.0f;
    }

    return (float)(20.0 * log10(rms));
}

static float get_freq(void)
{
    float bin_hz = (float)SAMPLE_RATE / FFT_SIZE;

    ESP_ERROR_CHECK(dsps_fft2r_fc32(fft_buf, FFT_SIZE));
    ESP_ERROR_CHECK(dsps_bit_rev2r_fc32(fft_buf, FFT_SIZE));
    dsps_cplx2reC_fc32(fft_buf, FFT_SIZE);

    float max_mag = 0.0f;
    int max_bin = -1;

    for (int i = 4; i < 80; ++i) {
        if (fft_buf[i] > max_mag && fft_buf[i] > FFT_MAG_THRESHOLD) {
            max_mag = fft_buf[i];
            max_bin = i;
        }
    }

    return (max_bin > 0) ? (max_bin * bin_hz) : 0.0f;
}

static void mic_task(void *arg)
{
    ESP_ERROR_CHECK(dsps_fft2r_init_fc32(NULL, FFT_SIZE));
    build_window();

    float ema_freq = 0.0f;
    float ema_db = -120.0f;
    int first = 1;

    while (1) {
        if (s_i2s_mutex != NULL) {
            xSemaphoreTake(s_i2s_mutex, portMAX_DELAY);
        }

        if (mic_read() != FFT_SIZE) {
            if (s_i2s_mutex != NULL) {
                xSemaphoreGive(s_i2s_mutex);
            }
            continue;
        }

        float raw_db = get_db();
        load_fft();
        float raw_freq = get_freq();

        if (first) {
            ema_freq = raw_freq;
            ema_db = raw_db;
            first = 0;
        } else {
            if (raw_freq > 0.0f) {
                ema_freq = EMA_ALPHA_FREQ * raw_freq + (1.0f - EMA_ALPHA_FREQ) * ema_freq;
            }
            ema_db = EMA_ALPHA_DB * raw_db + (1.0f - EMA_ALPHA_DB) * ema_db;
        }

        s_latest_db = ema_db;
        s_has_latest_freq = (ema_db > NOISE_DB_THRESHOLD) && (ema_freq > 0.0f);
        s_latest_freq = s_has_latest_freq ? ema_freq : 0.0f;
        s_has_latest_sample = true;

        if (s_i2s_mutex != NULL) {
            xSemaphoreGive(s_i2s_mutex);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

esp_err_t inmp441_init(void)
{
    s_i2s_mutex = xSemaphoreCreateMutex();
    if (s_i2s_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    i2s_init();
    return xTaskCreate(mic_task, "mic_task", 8192, NULL, 2, NULL) == pdPASS ? ESP_OK : ESP_FAIL;
}

esp_err_t inmp441_get_latest(float *frequency_hz, float *level_dbfs, bool *has_frequency)
{
    if (frequency_hz == NULL || level_dbfs == NULL || has_frequency == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_has_latest_sample) {
        return ESP_ERR_INVALID_STATE;
    }

    *frequency_hz = s_latest_freq;
    *level_dbfs = s_latest_db;
    *has_frequency = s_has_latest_freq;
    return ESP_OK;
}

esp_err_t inmp441_adc_quiet_begin(void)
{
    if (s_i2s_mutex == NULL || rx_chan == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_i2s_mutex, portMAX_DELAY);

    if (s_i2s_enabled) {
        ESP_ERROR_CHECK(i2s_channel_disable(rx_chan));
        s_i2s_enabled = false;
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    return ESP_OK;
}

esp_err_t inmp441_adc_quiet_end(void)
{
    if (s_i2s_mutex == NULL || rx_chan == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (!s_i2s_enabled) {
        ESP_ERROR_CHECK(i2s_channel_enable(rx_chan));
        s_i2s_enabled = true;
    }

    xSemaphoreGive(s_i2s_mutex);
    return ESP_OK;
}
