#include "i2c_bus.h"

#define I2C_SDA_GPIO GPIO_NUM_19
#define I2C_SCL_GPIO GPIO_NUM_22
#define I2C_BUS_FREQUENCY_HZ 100000

static i2c_master_bus_handle_t s_bus_handle;

esp_err_t i2c_bus_init(void)
{
    const i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,
        .flags = {
            .enable_internal_pullup = false,
            .allow_pd = false,
        },
    };

    return i2c_new_master_bus(&bus_config, &s_bus_handle);
}

i2c_master_bus_handle_t i2c_bus_get_handle(void)
{
    return s_bus_handle;
}

esp_err_t i2c_bus_add_device(uint8_t address,
                             i2c_master_dev_handle_t *device_handle)
{
    if (s_bus_handle == NULL || device_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address,
        .scl_speed_hz = I2C_BUS_FREQUENCY_HZ,
        .scl_wait_us = 0,
        .flags = {
            .disable_ack_check = false,
        },
    };

    return i2c_master_bus_add_device(s_bus_handle, &device_config,
                                     device_handle);
}
