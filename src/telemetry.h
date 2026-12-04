#pragma once

#include "esp_err.h"
#include "orientation.h"

esp_err_t telemetry_init(void);
esp_err_t telemetry_send_orientation(const orientation_t *orientation);
