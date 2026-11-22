#pragma once

#include <stdint.h>

// Both ESP32-S3 devices use this 8-byte little-endian payload.
#define ESPNOW_TARGETS_MAGIC UINT32_C(0x54475431)

typedef struct {
    uint32_t magic;
    int16_t speed_x100;
    int16_t turn_x100;
} espnow_targets_t;

_Static_assert(sizeof(espnow_targets_t) == 8, "Unexpected ESP-NOW targets size");
