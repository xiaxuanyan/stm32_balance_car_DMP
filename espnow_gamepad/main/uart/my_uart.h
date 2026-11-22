#pragma once

#include "esp_err.h"
#include "espnow_targets.h"

esp_err_t gamepad_uart_init(void);
void gamepad_uart_read_targets(espnow_targets_t *targets);
