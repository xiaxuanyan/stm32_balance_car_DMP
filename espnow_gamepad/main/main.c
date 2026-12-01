#include <math.h>
#include <stdbool.h>

#include "esp_log.h"
#include "esp_now.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gamepad_espnow.h"
#include "joystick.h"

#define SEND_PERIOD_MS 20
#define SEND_BACKOFF_MS 100
/* Targets are in encoder counts per 5 ms, scaled by 100 for transport. */
#define MAX_SPEED_X100 500
#define MAX_TURN_X100 500
#define FORWARD_SIGN 1
#define TURN_SIGN 1

static const char *const TAG = "APP";

static void show_joystick_diagnostics(void)
{
    ESP_LOGW(TAG, "ESP-NOW disabled. Check wiring, release the stick, then reset.");
    for (;;) {
        int raw_x, raw_y;
        const esp_err_t err = joystick_read_raw(&raw_x, &raw_y);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "ADC raw | GPIO4 X=%d GPIO5 Y=%d", raw_x, raw_y);
        } else {
            ESP_LOGW(TAG, "Joystick read failed: %s", esp_err_to_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

void app_main(void)
{
    const esp_err_t init_result = joystick_init();
    if (init_result != ESP_OK) {
        ESP_LOGE(TAG, "Joystick ADC init failed: %s", esp_err_to_name(init_result));
        return;
    }
    const esp_err_t calibrate_result = joystick_calibrate();
    if (calibrate_result != ESP_OK) {
        ESP_LOGE(TAG, "Joystick calibration failed: %s", esp_err_to_name(calibrate_result));
        show_joystick_diagnostics();
        return;
    }

    ESP_ERROR_CHECK(gamepad_espnow_init());
    ESP_LOGI(TAG, "ESP-NOW ready | joystick X (turn), Y (speed), sample period %d ms", SEND_PERIOD_MS);

    TickType_t last_wake = xTaskGetTickCount();
    TickType_t last_log = last_wake;
    unsigned busy_count = 0;
    unsigned no_mem_count = 0;
    esp_err_t last_send_error = ESP_OK;
    for (;;) {
        if (xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SEND_PERIOD_MS)) == pdFALSE) {
            last_wake = xTaskGetTickCount();
        }

        const TickType_t now = xTaskGetTickCount();
        const bool log_due = now - last_log >= pdMS_TO_TICKS(1000);
        if (log_due) {
            last_log = now;
        }

        float x, y;
        const esp_err_t read_result = joystick_read(&x, &y);
        if (read_result != ESP_OK) {
            if (log_due) {
                ESP_LOGW(TAG, "Joystick read failed: %s", esp_err_to_name(read_result));
            }
            continue;
        }

        const espnow_targets_t targets = {
            .magic = ESPNOW_TARGETS_MAGIC,
            .speed_x100 = (int16_t)lroundf(y * FORWARD_SIGN * MAX_SPEED_X100),
            .turn_x100 = (int16_t)lroundf(x * TURN_SIGN * MAX_TURN_X100),
        };
        const esp_err_t result = gamepad_espnow_send(&targets);
        if (result == ESP_ERR_NOT_FINISHED) {
            ++busy_count;
        } else if (result == ESP_ERR_ESPNOW_NO_MEM) {
            ++no_mem_count;
        } else if (result != ESP_OK) {
            last_send_error = result;
        }

        if (log_due) {
            const gamepad_espnow_tx_stats_t stats = gamepad_espnow_take_tx_stats();
            ESP_LOGI(TAG, "X=%.2f Y=%.2f speed=%.2f turn=%.2f | MAC ok=%u fail=%u busy=%u no_mem=%u",
                     (double)x, (double)y, targets.speed_x100 / 100.0, targets.turn_x100 / 100.0,
                     stats.mac_ok, stats.mac_fail, busy_count, no_mem_count);
            busy_count = 0;
            no_mem_count = 0;
            if (last_send_error != ESP_OK) {
                ESP_LOGW(TAG, "ESP-NOW send failed: %s", esp_err_to_name(last_send_error));
                last_send_error = ESP_OK;
            }
        }

        if (result == ESP_ERR_ESPNOW_NO_MEM) {
            vTaskDelay(pdMS_TO_TICKS(SEND_BACKOFF_MS));
            last_wake = xTaskGetTickCount();
        }
    }
}
