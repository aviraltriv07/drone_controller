#include "i2c_scanner.h"

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "i2c_bus.h"

static const char *TAG = "i2c_scan";

esp_err_t i2c_address_responds(uint8_t address, bool *responds)
{
    if (responds == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    const esp_err_t err =
        i2c_master_probe(i2c_bus_get_handle(), address, 50);
    if (err == ESP_OK) {
        *responds = true;
        return ESP_OK;
    }
    if (err == ESP_ERR_NOT_FOUND) {
        *responds = false;
        return ESP_OK;
    }

    return err;
}

esp_err_t scan_i2c(uint8_t *devices_found)
{
    if (devices_found == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    *devices_found = 0;
    ESP_LOGI(TAG, "Scanning 7-bit I2C addresses 0x08-0x77");

    for (uint8_t address = 0x08; address <= 0x77; ++address) {
        bool responds = false;
        const esp_err_t err = i2c_address_responds(address, &responds);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Probe failed at 0x%02X: %s",
                     address, esp_err_to_name(err));
            continue;
        }
        if (responds) {
            ESP_LOGI(TAG, "Device found at 0x%02X", address);
            ++(*devices_found);
        }
    }

    if (*devices_found == 0) {
        ESP_LOGW(TAG, "No I2C devices responded");
    }
    return ESP_OK;
}
