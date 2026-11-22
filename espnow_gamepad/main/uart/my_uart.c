#include "my_uart.h"

#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>

#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Pins connected to the onboard USB-UART bridge.
#define GAMEPAD_UART_TX_GPIO 43
#define GAMEPAD_UART_RX_GPIO 44

static const char *const TAG = "gamepad_uart";

esp_err_t gamepad_uart_init(void)
{
    const uart_config_t config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    // UART0 keeps the boot console pins connected to the board's USB-UART bridge.
    ESP_RETURN_ON_ERROR(uart_param_config(UART_NUM_0, &config), TAG, "UART0 config failed");
    ESP_RETURN_ON_ERROR(uart_set_pin(UART_NUM_0, GAMEPAD_UART_TX_GPIO, GAMEPAD_UART_RX_GPIO,
                                    UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE),
                        TAG, "UART0 pin setup failed");
    ESP_RETURN_ON_ERROR(uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0), TAG,
                        "UART0 driver install failed");
    uart_vfs_dev_use_driver(UART_NUM_0);
    return ESP_OK;
}

static bool parse_targets(const char *line, espnow_targets_t *targets)
{
    char *end;
    const float speed = strtof(line, &end);
    if (end == line) {
        return false;
    }
    while (isspace((unsigned char)*end)) {
        ++end;
    }
    if (*end != ',') {
        return false;
    }

    const char *const turn_start = end + 1;
    const float turn = strtof(turn_start, &end);
    if (end == turn_start) {
        return false;
    }
    while (isspace((unsigned char)*end)) {
        ++end;
    }
    if (*end != '\0' || !isfinite(speed) || !isfinite(turn) ||
        speed < -327.68f || speed > 327.67f || turn < -327.68f || turn > 327.67f) {
        return false;
    }

    *targets = (espnow_targets_t){
        .magic = ESPNOW_TARGETS_MAGIC,
        .speed_x100 = (int16_t)lroundf(speed * 100.0f),
        .turn_x100 = (int16_t)lroundf(turn * 100.0f),
    };
    return true;
}

void gamepad_uart_read_targets(espnow_targets_t *targets)
{
    char line[64];
    size_t used = 0;
    bool discard = false;

    for (;;) {
        uint8_t byte;
        const int count = uart_read_bytes(UART_NUM_0, &byte, 1, portMAX_DELAY);
        if (count < 0) {
            discard = true;
            vTaskDelay(1);
            continue;
        }
        if (count == 0) {
            continue;
        }

        if (byte == '\r' || byte == '\n') {
            if (used > 0 || discard) {
                line[used] = '\0';
                if (!discard && parse_targets(line, targets)) {
                    return;
                }
                ESP_LOGW(TAG, "Invalid command. Use speed,turn in [-327.68, 327.67]");
            }
            used = 0;
            discard = false;
        } else if (!discard) {
            if (used == sizeof(line) - 1 || byte == '\0') {
                discard = true;
            } else {
                line[used++] = (char)byte;
            }
        }
    }
}
