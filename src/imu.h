#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

typedef struct {
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    int32_t accel_mg[3];
    int32_t accel_mm_s2[3];
    int32_t gyro_mdps[3];

    bool mag_supported;
    bool mag_ready;
    bool mag_overflow;
    int16_t mag_raw[3];
    int32_t mag_milli_ut[3];
} imu_sample_t;

typedef struct {
    uint8_t address;
    uint8_t who_am_i;
    bool mag_supported;
    float mag_adjustment[3];
    i2c_master_dev_handle_t imu_device;
    i2c_master_dev_handle_t mag_device;
    uint16_t sample_rate_hz;
} imu_t;

esp_err_t imu_init(imu_t *imu, uint8_t address, uint16_t sample_rate_hz);
esp_err_t imu_read_sample(imu_t *imu, imu_sample_t *sample);
