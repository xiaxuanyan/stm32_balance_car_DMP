#pragma once

#include "esp_err.h"

esp_err_t joystick_init(void);

/* Keep the stick released while measuring its center. */
esp_err_t joystick_calibrate(void);

/* Average ADC counts for each axis, available before calibration. */
esp_err_t joystick_read_raw(int *x, int *y);

/* After successful calibration, x and y are normalized to [-1, 1]. */
esp_err_t joystick_read(float *x, float *y);
