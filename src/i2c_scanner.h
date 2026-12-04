#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

esp_err_t i2c_address_responds(uint8_t address, bool *responds);
esp_err_t scan_i2c(uint8_t *devices_found);
