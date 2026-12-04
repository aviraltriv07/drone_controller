#pragma once

#include <stdbool.h>

#include "esp_err.h"
#include "sensor_calibration.h"

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    bool initialized;
    bool magnetic_heading_used;
} orientation_t;

typedef struct {
    orientation_t angles;
    float time_constant_seconds;
    float magnetic_declination_deg;
    bool magnetic_reference_initialized;
} orientation_filter_t;

void orientation_init(orientation_filter_t *filter,
                      float time_constant_seconds,
                      float magnetic_declination_deg);
esp_err_t orientation_update(orientation_filter_t *filter,
                             const calibrated_sample_t *sample,
                             float delta_time_seconds,
                             orientation_t *orientation);
