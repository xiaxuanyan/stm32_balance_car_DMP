#pragma once

#include "esp_err.h"
#include "espnow_targets.h"

esp_err_t gamepad_espnow_init(void);
esp_err_t gamepad_espnow_send(const espnow_targets_t *targets);
