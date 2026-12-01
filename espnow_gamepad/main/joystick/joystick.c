#include "joystick.h"

#include <stddef.h>

#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* ESP32-S3: GPIO4 = ADC1_CH3, GPIO5 = ADC1_CH4. */
#define JOYSTICK_X_CHANNEL ADC_CHANNEL_3
#define JOYSTICK_Y_CHANNEL ADC_CHANNEL_4
#define JOYSTICK_ADC_MAX 4095
#define JOYSTICK_DEADZONE 128
#define JOYSTICK_SAMPLES_PER_AXIS 4
#define JOYSTICK_CENTER_READS 8

static adc_oneshot_unit_handle_t adc;
static int center_x;
static int center_y;

esp_err_t joystick_read_raw(int *x, int *y)
{
    int sum_x = 0;
    int sum_y = 0;
    for (int i = 0; i < JOYSTICK_SAMPLES_PER_AXIS; ++i) {
        int raw_x, raw_y;
        esp_err_t err = adc_oneshot_read(adc, JOYSTICK_X_CHANNEL, &raw_x);
        if (err != ESP_OK) {
            return err;
        }
        err = adc_oneshot_read(adc, JOYSTICK_Y_CHANNEL, &raw_y);
        if (err != ESP_OK) {
            return err;
        }
        sum_x += raw_x;
        sum_y += raw_y;
    }
    *x = sum_x / JOYSTICK_SAMPLES_PER_AXIS;
    *y = sum_y / JOYSTICK_SAMPLES_PER_AXIS;
    return ESP_OK;
}

esp_err_t joystick_init(void)
{
    const adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_1,
    };
    esp_err_t err = adc_oneshot_new_unit(&unit_config, &adc);
    if (err != ESP_OK) {
        return err;
    }

    const adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    err = adc_oneshot_config_channel(adc, JOYSTICK_X_CHANNEL, &channel_config);
    if (err != ESP_OK) {
        goto cleanup;
    }
    err = adc_oneshot_config_channel(adc, JOYSTICK_Y_CHANNEL, &channel_config);
    if (err != ESP_OK) {
        goto cleanup;
    }
    return ESP_OK;

cleanup:
    (void)adc_oneshot_del_unit(adc);
    adc = NULL;
    return err;
}

esp_err_t joystick_calibrate(void)
{
    int sum_x = 0;
    int sum_y = 0;
    for (int i = 0; i < JOYSTICK_CENTER_READS; ++i) {
        int raw_x, raw_y;
        const esp_err_t err = joystick_read_raw(&raw_x, &raw_y);
        if (err != ESP_OK) {
            return err;
        }
        sum_x += raw_x;
        sum_y += raw_y;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    const int measured_x = sum_x / JOYSTICK_CENTER_READS;
    const int measured_y = sum_y / JOYSTICK_CENTER_READS;
    if (measured_x < JOYSTICK_ADC_MAX / 4 || measured_x > JOYSTICK_ADC_MAX * 3 / 4 ||
        measured_y < JOYSTICK_ADC_MAX / 4 || measured_y > JOYSTICK_ADC_MAX * 3 / 4) {
        ESP_LOGE("joystick", "Invalid center X=%d Y=%d. Release the stick and check wiring.",
                 measured_x, measured_y);
        return ESP_ERR_INVALID_STATE;
    }
    center_x = measured_x;
    center_y = measured_y;
    ESP_LOGI("joystick", "ADC center X=%d Y=%d", center_x, center_y);
    return ESP_OK;
}

static float normalize_axis(int raw, int center)
{
    const int delta = raw - center;
    if (delta > JOYSTICK_DEADZONE) {
        return (float)(delta - JOYSTICK_DEADZONE) /
               (JOYSTICK_ADC_MAX - center - JOYSTICK_DEADZONE);
    }
    if (delta < -JOYSTICK_DEADZONE) {
        return (float)(delta + JOYSTICK_DEADZONE) / (center - JOYSTICK_DEADZONE);
    }
    return 0.0f;
}

esp_err_t joystick_read(float *x, float *y)
{
    int raw_x, raw_y;
    const esp_err_t err = joystick_read_raw(&raw_x, &raw_y);
    if (err != ESP_OK) {
        return err;
    }

    *x = normalize_axis(raw_x, center_x);
    *y = normalize_axis(raw_y, center_y);
    return ESP_OK;
}
