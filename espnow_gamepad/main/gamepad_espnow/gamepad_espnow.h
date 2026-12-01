#pragma once

#include "esp_err.h"
#include "espnow_targets.h"

typedef struct {
    unsigned mac_ok;
    unsigned mac_fail;
} gamepad_espnow_tx_stats_t;

esp_err_t gamepad_espnow_init(void);
/* Returns ESP_ERR_NOT_FINISHED while the previous packet is pending. */
esp_err_t gamepad_espnow_send(const espnow_targets_t *targets);
gamepad_espnow_tx_stats_t gamepad_espnow_take_tx_stats(void);
