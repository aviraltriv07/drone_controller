#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "imu.h"

typedef struct {
    float accel_g[3];
    float gyro_dps[3];
    float mag_ut[3];
    bool mag_valid;
} calibrated_sample_t;

typedef struct {
    float accel_bias_g[3];
    float gyro_bias_dps[3];
    bool accel_gyro_valid;

    uint32_t stationary_sample_count;
    float accel_sum_raw[3];
    float gyro_sum_raw[3];
    float gyro_squared_sum_raw[3];

    int32_t mag_min_milli_ut[3];
    int32_t mag_max_milli_ut[3];
    uint32_t mag_sample_count;
    float mag_hard_iron_ut[3];
    float mag_scale[3];
    bool mag_valid;
} sensor_calibration_t;

void sensor_calibration_init(sensor_calibration_t *calibration);
esp_err_t sensor_calibration_add_stationary_sample(
    sensor_calibration_t *calibration, const imu_sample_t *sample);
esp_err_t sensor_calibration_finish_stationary(
    sensor_calibration_t *calibration);
void sensor_calibration_add_magnetometer_sample(
    sensor_calibration_t *calibration, const imu_sample_t *sample);
esp_err_t sensor_calibration_finish_magnetometer(
    sensor_calibration_t *calibration);
esp_err_t sensor_calibration_apply(
    const sensor_calibration_t *calibration, const imu_sample_t *sample,
    calibrated_sample_t *calibrated);
