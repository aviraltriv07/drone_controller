#include <stdbool.h>
#include <math.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.h"
#include "i2c_scanner.h"
#include "imu.h"
#include "orientation.h"
#include "sensor_calibration.h"
#include "telemetry.h"

#define IMU_SAMPLE_RATE_HZ 100
#define OUTPUT_RATE_HZ 10
#define STATIONARY_CALIBRATION_SAMPLES (IMU_SAMPLE_RATE_HZ * 2)
#define MAG_CALIBRATION_DURATION_MS 20000
#define COMPLEMENTARY_TIME_CONSTANT_SECONDS 0.25f
#define MAGNETIC_DECLINATION_DEG 0.0f

#if ((IMU_SAMPLE_RATE_HZ != 50) && (IMU_SAMPLE_RATE_HZ != 100)) || \
    (IMU_SAMPLE_RATE_HZ % OUTPUT_RATE_HZ != 0)
#error "Choose 50 or 100 Hz; OUTPUT_RATE_HZ must divide the sample rate"
#endif

static const char *TAG = "app";

static const char *reset_reason_name(esp_reset_reason_t reason)
{
    switch (reason) {
    case ESP_RST_POWERON:
        return "power-on";
    case ESP_RST_EXT:
        return "external reset";
    case ESP_RST_SW:
        return "software reset";
    case ESP_RST_PANIC:
        return "panic";
    case ESP_RST_INT_WDT:
        return "interrupt watchdog";
    case ESP_RST_TASK_WDT:
        return "task watchdog";
    case ESP_RST_WDT:
        return "other watchdog";
    case ESP_RST_DEEPSLEEP:
        return "deep sleep";
    case ESP_RST_BROWNOUT:
        return "brownout";
    case ESP_RST_SDIO:
        return "SDIO";
    default:
        return "other/unknown";
    }
}

static esp_err_t calibrate_stationary_sensors(
    imu_t *imu, sensor_calibration_t *calibration, TickType_t sample_period)
{
    ESP_LOGW(TAG,
             "Gyro/accel calibration: place IMU flat, +Z upward, and keep it still for 2 seconds");
    sensor_calibration_init(calibration);

    while (calibration->stationary_sample_count <
           STATIONARY_CALIBRATION_SAMPLES) {
        imu_sample_t sample = {0};
        const esp_err_t err = imu_read_sample(imu, &sample);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "I2C error during stationary calibration: %s",
                     esp_err_to_name(err));
            return err;
        }
        const esp_err_t add_err =
            sensor_calibration_add_stationary_sample(calibration, &sample);
        if (add_err != ESP_OK) {
            return add_err;
        }
        vTaskDelay(sample_period);
    }

    const esp_err_t err = sensor_calibration_finish_stationary(calibration);
    if (err != ESP_OK) {
        ESP_LOGE(TAG,
                 "Stationary calibration rejected. Keep the board level and still, then reset.");
        return err;
    }
    ESP_LOGI(TAG, "Accel offset and gyro bias calibration complete");
    return ESP_OK;
}

static esp_err_t calibrate_magnetometer(
    imu_t *imu, sensor_calibration_t *calibration, TickType_t sample_period)
{
    if (!imu->mag_supported) {
        ESP_LOGW(TAG, "Magnetometer was not detected; yaw will be gyro-integrated only");
        return ESP_ERR_NOT_SUPPORTED;
    }

    ESP_LOGW(TAG,
             "Mag calibration for 20 seconds: slowly rotate the IMU through all orientations, away from metal/magnets");
    const int64_t start_us = esp_timer_get_time();
    int64_t last_progress_us = start_us;
    while ((esp_timer_get_time() - start_us) <
           (int64_t)MAG_CALIBRATION_DURATION_MS * 1000) {
        imu_sample_t sample = {0};
        const esp_err_t err = imu_read_sample(imu, &sample);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "I2C error during magnetometer calibration: %s",
                     esp_err_to_name(err));
            return err;
        }
        sensor_calibration_add_magnetometer_sample(calibration, &sample);

        const int64_t now_us = esp_timer_get_time();
        if (now_us - last_progress_us >= 1000000) {
            ESP_LOGI(TAG, "Mag calibration samples collected: %lu",
                     (unsigned long)calibration->mag_sample_count);
            last_progress_us = now_us;
        }
        vTaskDelay(sample_period);
    }

    const esp_err_t err =
        sensor_calibration_finish_magnetometer(calibration);
    if (err != ESP_OK) {
        ESP_LOGW(TAG,
                 "Mag calibration did not cover a valid 3D field; yaw will remain gyro-only");
        return err;
    }
    ESP_LOGI(TAG, "Magnetometer hard/soft-iron (axis scale) calibration accepted");
    return ESP_OK;
}

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32 + MPU9250 orientation test (ESP-IDF C)");
    ESP_LOGI(TAG, "Reset reason: %s", reset_reason_name(esp_reset_reason()));

    esp_err_t err = i2c_bus_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus init failed: %s", esp_err_to_name(err));
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    ESP_LOGI(TAG, "I2C started: SDA=GPIO19, SCL=GPIO22, 100 kHz");

    uint8_t devices_found = 0;
    (void)scan_i2c(&devices_found);

    imu_t imu = {0};
    bool imu_ready = false;
    for (uint8_t address = 0x68; address <= 0x69; ++address) {
        bool responds = false;
        err = i2c_address_responds(address, &responds);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Probe failed at 0x%02X: %s",
                     address, esp_err_to_name(err));
            continue;
        }
        if (!responds) {
            continue;
        }

        err = imu_init(&imu, address, IMU_SAMPLE_RATE_HZ);
        if (err == ESP_OK) {
            imu_ready = true;
            break;
        }
        ESP_LOGW(TAG, "IMU at 0x%02X initialization failed: %s",
                 address, esp_err_to_name(err));
    }

    if (!imu_ready) {
        ESP_LOGE(TAG, "No supported MPU-compatible device; check sensor, wiring, and power");
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    const TickType_t sample_period =
        pdMS_TO_TICKS(1000 / IMU_SAMPLE_RATE_HZ);
    sensor_calibration_t calibration = {0};
    if (calibrate_stationary_sensors(&imu, &calibration, sample_period) != ESP_OK) {
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    (void)calibrate_magnetometer(&imu, &calibration, sample_period);

    orientation_filter_t filter;
    orientation_init(&filter, COMPLEMENTARY_TIME_CONSTANT_SECONDS,
                     MAGNETIC_DECLINATION_DEG);
    ESP_LOGI(TAG, "Starting USB serial telemetry at 115200 baud");
    err = telemetry_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Telemetry UART initialization failed: %s",
                 esp_err_to_name(err));
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    TickType_t last_wake = xTaskGetTickCount();
    const int64_t sample_period_us = 1000000 / IMU_SAMPLE_RATE_HZ;
    int64_t previous_sample_us = esp_timer_get_time();
    uint32_t samples_since_output = 0;

    while (true) {
        vTaskDelayUntil(&last_wake, sample_period);

        imu_sample_t raw_sample = {0};
        err = imu_read_sample(&imu, &raw_sample);
        if (err != ESP_OK) {
            continue;
        }

        const int64_t now_us = esp_timer_get_time();
        float delta_time_seconds =
            (float)(now_us - previous_sample_us) / 1000000.0f;
        previous_sample_us = now_us;
        if (delta_time_seconds <= 0.0f || delta_time_seconds > 0.2f) {
            delta_time_seconds = (float)sample_period_us / 1000000.0f;
        }

        calibrated_sample_t calibrated = {0};
        err = sensor_calibration_apply(&calibration, &raw_sample, &calibrated);
        if (err != ESP_OK) {
            continue;
        }

        orientation_t orientation = {0};
        err = orientation_update(&filter, &calibrated,
                                 delta_time_seconds, &orientation);
        if (err != ESP_OK) {
            continue;
        }

        if (++samples_since_output >= IMU_SAMPLE_RATE_HZ / OUTPUT_RATE_HZ) {
            samples_since_output = 0;
            (void)telemetry_send_orientation(&orientation);
        }
    }
}
