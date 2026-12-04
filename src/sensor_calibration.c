#include "sensor_calibration.h"

#include <math.h>
#include <string.h>

#define ACCEL_COUNTS_PER_G 16384.0f
#define GYRO_COUNTS_PER_DPS 131.0f

void sensor_calibration_init(sensor_calibration_t *calibration)
{
    if (calibration != NULL) {
        memset(calibration, 0, sizeof(*calibration));
    }
}

esp_err_t sensor_calibration_add_stationary_sample(
    sensor_calibration_t *calibration, const imu_sample_t *sample)
{
    if (calibration == NULL || sample == NULL ||
        calibration->accel_gyro_valid) {
        return ESP_ERR_INVALID_ARG;
    }

    for (size_t axis = 0; axis < 3; ++axis) {
        calibration->accel_sum_raw[axis] += sample->accel_raw[axis];
        calibration->gyro_sum_raw[axis] += sample->gyro_raw[axis];
        calibration->gyro_squared_sum_raw[axis] +=
            (float)sample->gyro_raw[axis] * sample->gyro_raw[axis];
    }
    ++calibration->stationary_sample_count;
    return ESP_OK;
}

esp_err_t sensor_calibration_finish_stationary(
    sensor_calibration_t *calibration)
{
    if (calibration == NULL || calibration->stationary_sample_count < 100) {
        return ESP_ERR_INVALID_STATE;
    }

    const float count = (float)calibration->stationary_sample_count;
    float average_accel[3];
    float average_gyro[3];
    float accel_magnitude_squared = 0.0f;

    for (size_t axis = 0; axis < 3; ++axis) {
        average_accel[axis] = calibration->accel_sum_raw[axis] / count;
        average_gyro[axis] = calibration->gyro_sum_raw[axis] / count;
        const float mean_gyro_squared =
            calibration->gyro_squared_sum_raw[axis] / count;
        const float variance_raw =
            fmaxf(0.0f, mean_gyro_squared - average_gyro[axis] * average_gyro[axis]);
        const float gyro_std_dps = sqrtf(variance_raw) / GYRO_COUNTS_PER_DPS;

        if (gyro_std_dps > 1.5f ||
            fabsf(average_gyro[axis] / GYRO_COUNTS_PER_DPS) > 10.0f) {
            return ESP_ERR_INVALID_STATE;
        }
        accel_magnitude_squared +=
            (average_accel[axis] / ACCEL_COUNTS_PER_G) *
            (average_accel[axis] / ACCEL_COUNTS_PER_G);
    }

    const float accel_magnitude = sqrtf(accel_magnitude_squared);
    if (accel_magnitude < 0.85f || accel_magnitude > 1.15f ||
        fabsf(average_accel[0] / ACCEL_COUNTS_PER_G) > 0.25f ||
        fabsf(average_accel[1] / ACCEL_COUNTS_PER_G) > 0.25f ||
        average_accel[2] / ACCEL_COUNTS_PER_G < 0.75f) {
        return ESP_ERR_INVALID_STATE;
    }

    for (size_t axis = 0; axis < 3; ++axis) {
        const float expected_accel_g = axis == 2 ? 1.0f : 0.0f;
        calibration->accel_bias_g[axis] =
            average_accel[axis] / ACCEL_COUNTS_PER_G - expected_accel_g;
        calibration->gyro_bias_dps[axis] =
            average_gyro[axis] / GYRO_COUNTS_PER_DPS;
    }

    calibration->accel_gyro_valid = true;
    return ESP_OK;
}

void sensor_calibration_add_magnetometer_sample(
    sensor_calibration_t *calibration, const imu_sample_t *sample)
{
    if (calibration == NULL || sample == NULL || !sample->mag_supported ||
        !sample->mag_ready || sample->mag_overflow || calibration->mag_valid) {
        return;
    }

    for (size_t axis = 0; axis < 3; ++axis) {
        const int32_t value = sample->mag_milli_ut[axis];
        if (calibration->mag_sample_count == 0) {
            calibration->mag_min_milli_ut[axis] = value;
            calibration->mag_max_milli_ut[axis] = value;
        } else {
            if (value < calibration->mag_min_milli_ut[axis]) {
                calibration->mag_min_milli_ut[axis] = value;
            }
            if (value > calibration->mag_max_milli_ut[axis]) {
                calibration->mag_max_milli_ut[axis] = value;
            }
        }
    }
    ++calibration->mag_sample_count;
}

esp_err_t sensor_calibration_finish_magnetometer(
    sensor_calibration_t *calibration)
{
    if (calibration == NULL || calibration->mag_sample_count < 100) {
        return ESP_ERR_INVALID_STATE;
    }

    float radius_ut[3];
    float average_radius_ut = 0.0f;
    for (size_t axis = 0; axis < 3; ++axis) {
        const int32_t span =
            calibration->mag_max_milli_ut[axis] -
            calibration->mag_min_milli_ut[axis];
        radius_ut[axis] = span / 2000.0f;
        if (radius_ut[axis] < 10.0f || radius_ut[axis] > 100.0f) {
            return ESP_ERR_INVALID_STATE;
        }
        average_radius_ut += radius_ut[axis] / 3.0f;
        calibration->mag_hard_iron_ut[axis] =
            (calibration->mag_max_milli_ut[axis] +
             calibration->mag_min_milli_ut[axis]) /
            2000.0f;
    }

    if (average_radius_ut < 15.0f || average_radius_ut > 100.0f) {
        return ESP_ERR_INVALID_STATE;
    }
    for (size_t axis = 0; axis < 3; ++axis) {
        calibration->mag_scale[axis] = average_radius_ut / radius_ut[axis];
        if (calibration->mag_scale[axis] < 0.4f ||
            calibration->mag_scale[axis] > 2.5f) {
            return ESP_ERR_INVALID_STATE;
        }
    }

    calibration->mag_valid = true;
    return ESP_OK;
}

esp_err_t sensor_calibration_apply(
    const sensor_calibration_t *calibration, const imu_sample_t *sample,
    calibrated_sample_t *calibrated)
{
    if (calibration == NULL || sample == NULL || calibrated == NULL ||
        !calibration->accel_gyro_valid) {
        return ESP_ERR_INVALID_STATE;
    }

    memset(calibrated, 0, sizeof(*calibrated));
    for (size_t axis = 0; axis < 3; ++axis) {
        calibrated->accel_g[axis] =
            sample->accel_raw[axis] / ACCEL_COUNTS_PER_G -
            calibration->accel_bias_g[axis];
        calibrated->gyro_dps[axis] =
            sample->gyro_raw[axis] / GYRO_COUNTS_PER_DPS -
            calibration->gyro_bias_dps[axis];
    }

    if (calibration->mag_valid && sample->mag_supported &&
        sample->mag_ready && !sample->mag_overflow) {
        for (size_t axis = 0; axis < 3; ++axis) {
            calibrated->mag_ut[axis] =
                (sample->mag_milli_ut[axis] / 1000.0f -
                 calibration->mag_hard_iron_ut[axis]) *
                calibration->mag_scale[axis];
        }
        calibrated->mag_valid = true;
    }

    return ESP_OK;
}
