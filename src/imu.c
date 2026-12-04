#include "imu.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.h"

static const char *TAG = "imu";

enum {
    REG_WHO_AM_I = 0x75,
    REG_PWR_MGMT_1 = 0x6B,
    REG_PWR_MGMT_2 = 0x6C,
    REG_CONFIG = 0x1A,
    REG_SMPLRT_DIV = 0x19,
    REG_GYRO_CONFIG = 0x1B,
    REG_ACCEL_CONFIG = 0x1C,
    REG_ACCEL_XOUT_H = 0x3B,
    REG_INT_PIN_CFG = 0x37,

    MAG_ADDRESS = 0x0C,
    MAG_REG_WIA = 0x00,
    MAG_REG_ST1 = 0x02,
    MAG_REG_DATA = 0x03,
    MAG_REG_CONTROL_1 = 0x0A,
    MAG_REG_FUSE_ROM = 0x0F,
    MAG_REG_ASA_X = 0x10,
};

static esp_err_t write_register(i2c_master_dev_handle_t device,
                                uint8_t reg, uint8_t value)
{
    const uint8_t data[] = {reg, value};
    return i2c_master_transmit(device, data, sizeof(data), 100);
}

static esp_err_t read_registers(i2c_master_dev_handle_t device,
                                uint8_t first_reg, uint8_t *buffer,
                                size_t count)
{
    return i2c_master_transmit_receive(device, &first_reg, 1, buffer, count,
                                       100);
}

static int16_t read_i16_be(const uint8_t *data)
{
    const uint16_t value = ((uint16_t)data[0] << 8) | data[1];
    return (int16_t)value;
}

static int16_t read_i16_le(const uint8_t *data)
{
    const uint16_t value = ((uint16_t)data[1] << 8) | data[0];
    return (int16_t)value;
}

static esp_err_t initialize_magnetometer(imu_t *imu)
{
    esp_err_t err = write_register(imu->imu_device, REG_INT_PIN_CFG, 0x02);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    err = i2c_bus_add_device(MAG_ADDRESS, &imu->mag_device);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t id = 0;
    err = read_registers(imu->mag_device, MAG_REG_WIA, &id, 1);
    if (err != ESP_OK) {
        return err;
    }
    if (id != 0x48) {
        ESP_LOGW(TAG, "Device at 0x0C has WIA=0x%02X, expected AK8963 ID 0x48",
                 id);
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "AK8963-compatible magnetometer detected (WIA=0x48)");

    uint8_t asa[3] = {0};
    err = write_register(imu->mag_device, MAG_REG_CONTROL_1, 0x00);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    err = write_register(imu->mag_device, MAG_REG_CONTROL_1, MAG_REG_FUSE_ROM);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    err = read_registers(imu->mag_device, MAG_REG_ASA_X, asa, sizeof(asa));
    if (err != ESP_OK) {
        return err;
    }

    for (size_t axis = 0; axis < 3; ++axis) {
        imu->mag_adjustment[axis] =
            ((float)asa[axis] - 128.0f) / 256.0f + 1.0f;
    }

    err = write_register(imu->mag_device, MAG_REG_CONTROL_1, 0x00);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    /* Continuous measurement mode 2, 16-bit output, 100 Hz. */
    err = write_register(imu->mag_device, MAG_REG_CONTROL_1, 0x16);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    return ESP_OK;
}

esp_err_t imu_init(imu_t *imu, uint8_t address, uint16_t sample_rate_hz)
{
    if (imu == NULL || (address != 0x68 && address != 0x69) ||
        sample_rate_hz < 4 || sample_rate_hz > 1000 ||
        (1000 % sample_rate_hz) != 0) {
        return ESP_ERR_INVALID_ARG;
    }
    memset(imu, 0, sizeof(*imu));
    imu->address = address;
    imu->sample_rate_hz = sample_rate_hz;
    for (size_t axis = 0; axis < 3; ++axis) {
        imu->mag_adjustment[axis] = 1.0f;
    }

    esp_err_t err = i2c_bus_add_device(address, &imu->imu_device);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not create I2C device handle: %s",
                 esp_err_to_name(err));
        return err;
    }

    err = read_registers(imu->imu_device, REG_WHO_AM_I, &imu->who_am_i, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not read WHO_AM_I at 0x%02X: %s",
                 address, esp_err_to_name(err));
        return err;
    }
    ESP_LOGI(TAG, "Device at 0x%02X: WHO_AM_I=0x%02X",
             address, imu->who_am_i);

    switch (imu->who_am_i) {
    case 0x71:
        ESP_LOGI(TAG, "MPU9250-compatible register identity");
        break;
    case 0x73:
        ESP_LOGI(TAG, "MPU9255-compatible register identity");
        break;
    case 0x70:
        ESP_LOGI(TAG, "MPU6500-compatible identity; no magnetometer assumed");
        break;
    case 0x68:
        ESP_LOGI(TAG, "MPU6050-compatible identity; no magnetometer assumed");
        break;
    default:
        ESP_LOGE(TAG, "Unrecognized WHO_AM_I; refusing to configure device");
        return ESP_ERR_NOT_SUPPORTED;
    }

    err = write_register(imu->imu_device, REG_PWR_MGMT_1, 0x80);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not reset IMU: %s", esp_err_to_name(err));
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(100));

    const uint8_t sample_rate_divider =
        (uint8_t)(1000 / sample_rate_hz - 1);
    const uint8_t registers[][2] = {
        {REG_PWR_MGMT_1, 0x01},        /* Select gyro X clock. */
        {REG_PWR_MGMT_2, 0x00},        /* Enable all six motion axes. */
        {REG_CONFIG, 0x03},            /* DLPF setting; base rate is 1 kHz. */
        {REG_SMPLRT_DIV, sample_rate_divider},
        {REG_GYRO_CONFIG, 0x00},       /* +/-250 degrees/second. */
        {REG_ACCEL_CONFIG, 0x00},      /* +/-2 g. */
    };
    for (size_t i = 0; i < sizeof(registers) / sizeof(registers[0]); ++i) {
        err = write_register(imu->imu_device, registers[i][0],
                             registers[i][1]);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "IMU configuration failed at register 0x%02X: %s",
                     registers[i][0], esp_err_to_name(err));
            return err;
        }
    }

    vTaskDelay(pdMS_TO_TICKS(10));
    ESP_LOGI(TAG, "Configured sample rate: %u Hz", sample_rate_hz);
    if (imu->who_am_i == 0x71 || imu->who_am_i == 0x73) {
        err = initialize_magnetometer(imu);
        if (err == ESP_OK) {
            imu->mag_supported = true;
        } else {
            ESP_LOGW(TAG, "AK8963 not available/initialized (%s); continuing with accel/gyro",
                     esp_err_to_name(err));
        }
    } else {
        ESP_LOGI(TAG, "Magnetometer not assumed for this detected IMU");
    }
    return ESP_OK;
}

static esp_err_t read_magnetometer(imu_t *imu, imu_sample_t *sample)
{
    uint8_t status = 0;
    esp_err_t err = read_registers(imu->mag_device, MAG_REG_ST1, &status, 1);
    if (err != ESP_OK || (status & 0x01) == 0) {
        return err;
    }

    uint8_t data[7] = {0};
    err = read_registers(imu->mag_device, MAG_REG_DATA, data, sizeof(data));
    if (err != ESP_OK) {
        return err;
    }

    sample->mag_overflow = (data[6] & 0x08) != 0;
    if (sample->mag_overflow) {
        return ESP_OK;
    }

    sample->mag_ready = true;
    for (size_t axis = 0; axis < 3; ++axis) {
        sample->mag_raw[axis] = read_i16_le(&data[axis * 2]);
        sample->mag_milli_ut[axis] = (int32_t)lroundf(
            sample->mag_raw[axis] * (4912.0f / 32760.0f) *
            imu->mag_adjustment[axis] * 1000.0f);
    }
    return ESP_OK;
}

esp_err_t imu_read_sample(imu_t *imu, imu_sample_t *sample)
{
    if (imu == NULL || sample == NULL || imu->imu_device == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(sample, 0, sizeof(*sample));
    sample->mag_supported = imu->mag_supported;

    uint8_t data[14] = {0};
    esp_err_t err = read_registers(imu->imu_device, REG_ACCEL_XOUT_H,
                                   data, sizeof(data));
    if (err != ESP_OK) {
        return err;
    }

    for (size_t axis = 0; axis < 3; ++axis) {
        sample->accel_raw[axis] = read_i16_be(&data[axis * 2]);
        sample->gyro_raw[axis] = read_i16_be(&data[8 + axis * 2]);

        sample->accel_mg[axis] = (int32_t)lroundf(
            sample->accel_raw[axis] * (1000.0f / 16384.0f));
        sample->accel_mm_s2[axis] = (int32_t)lroundf(
            sample->accel_raw[axis] * (9.80665f * 1000.0f / 16384.0f));
        sample->gyro_mdps[axis] = (int32_t)lroundf(
            sample->gyro_raw[axis] * (1000.0f / 131.0f));
    }

    if (imu->mag_supported) {
        return read_magnetometer(imu, sample);
    }
    return ESP_OK;
}
