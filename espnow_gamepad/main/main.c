#include "esp_log.h"
#include "gamepad_espnow.h"
#include "my_uart.h"

void app_main(void)
{
    ESP_ERROR_CHECK(gamepad_uart_init());
    ESP_ERROR_CHECK(gamepad_espnow_init());
    ESP_LOGI("APP", "UART0 115200 8N1: send speed,turn followed by Enter");

    for (;;) {
        espnow_targets_t targets;
        gamepad_uart_read_targets(&targets);
        const esp_err_t result = gamepad_espnow_send(&targets);
        if (result == ESP_OK) {
            ESP_LOGI("APP", "TX queued | speed=%.2f turn=%.2f",
                     targets.speed_x100 / 100.0, targets.turn_x100 / 100.0);
        } else {
            ESP_LOGW("APP", "ESP-NOW send failed: %s", esp_err_to_name(result));
        }
    }
}
