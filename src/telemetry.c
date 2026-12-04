#include "telemetry.h"

#include <math.h>
#include <stdio.h>
#include <stdint.h>

#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define TELEMETRY_UART UART_NUM_0
#define TELEMETRY_BAUD_RATE 115200
#define TELEMETRY_QUEUE_LENGTH 8
#define TELEMETRY_PACKET_CAPACITY 80
#define TELEMETRY_TX_TASK_STACK_SIZE 3072
#define TELEMETRY_TX_TASK_PRIORITY 5

enum {
    FLAG_MAGNETIC_HEADING_USED = 1U << 0,
    FLAG_TRANSMISSION_ERROR_SEEN = 1U << 1,
};

typedef struct {
    uint16_t length;
    char bytes[TELEMETRY_PACKET_CAPACITY];
} telemetry_packet_t;

static QueueHandle_t s_tx_queue;
static uint32_t s_sequence;
static uint32_t s_transmission_errors;
static portMUX_TYPE s_error_mux = portMUX_INITIALIZER_UNLOCKED;

static uint16_t crc16_ccitt_false(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000) != 0
                      ? (uint16_t)((crc << 1) ^ 0x1021)
                      : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static uint32_t transmission_error_count(void)
{
    uint32_t count;
    portENTER_CRITICAL(&s_error_mux);
    count = s_transmission_errors;
    portEXIT_CRITICAL(&s_error_mux);
    return count;
}

static void record_transmission_error(void)
{
    portENTER_CRITICAL(&s_error_mux);
    ++s_transmission_errors;
    portEXIT_CRITICAL(&s_error_mux);
}

static void uart_transmit_task(void *argument)
{
    (void)argument;
    telemetry_packet_t packet;

    while (true) {
        if (xQueueReceive(s_tx_queue, &packet, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        const int written =
            uart_write_bytes(TELEMETRY_UART, packet.bytes, packet.length);
        if (written != packet.length ||
            uart_wait_tx_done(TELEMETRY_UART, pdMS_TO_TICKS(200)) != ESP_OK) {
            record_transmission_error();
        }
    }
}

esp_err_t telemetry_init(void)
{
    if (s_tx_queue != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    const uart_config_t uart_config = {
        .baud_rate = TELEMETRY_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .rx_glitch_filt_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT,
        .flags = {
            .allow_pd = false,
            .backup_before_sleep = false,
        },
    };

    esp_err_t err = uart_param_config(TELEMETRY_UART, &uart_config);
    if (err != ESP_OK) {
        return err;
    }
    err = uart_set_pin(TELEMETRY_UART, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        return err;
    }

    if (!uart_is_driver_installed(TELEMETRY_UART)) {
        err = uart_driver_install(TELEMETRY_UART, 256, 512, 0, NULL, 0);
        if (err != ESP_OK) {
            return err;
        }
    }

    s_tx_queue = xQueueCreate(TELEMETRY_QUEUE_LENGTH,
                              sizeof(telemetry_packet_t));
    if (s_tx_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }

    (void)uart_wait_tx_done(TELEMETRY_UART, pdMS_TO_TICKS(1000));
    if (xTaskCreate(uart_transmit_task, "uart_telemetry",
                    TELEMETRY_TX_TASK_STACK_SIZE, NULL,
                    TELEMETRY_TX_TASK_PRIORITY, NULL) != pdPASS) {
        vQueueDelete(s_tx_queue);
        s_tx_queue = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t telemetry_send_orientation(const orientation_t *orientation)
{
    if (orientation == NULL || !orientation->initialized ||
        s_tx_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    telemetry_packet_t packet = {0};
    uint8_t flags = orientation->magnetic_heading_used
                        ? FLAG_MAGNETIC_HEADING_USED
                        : 0;
    if (transmission_error_count() != 0) {
        flags |= FLAG_TRANSMISSION_ERROR_SEEN;
    }

    const int32_t roll_cdeg = (int32_t)lroundf(orientation->roll_deg * 100.0f);
    const int32_t pitch_cdeg =
        (int32_t)lroundf(orientation->pitch_deg * 100.0f);
    const int32_t yaw_cdeg = (int32_t)lroundf(orientation->yaw_deg * 100.0f);
    const uint64_t timestamp_ms = (uint64_t)(esp_timer_get_time() / 1000);

    const int payload_length = snprintf(
        packet.bytes, sizeof(packet.bytes),
        "@1,%lu,%llu,%ld,%ld,%ld,%u",
        (unsigned long)s_sequence++,
        (unsigned long long)timestamp_ms,
        (long)roll_cdeg, (long)pitch_cdeg, (long)yaw_cdeg, (unsigned)flags);
    if (payload_length < 0 ||
        (size_t)payload_length + 7 >= sizeof(packet.bytes)) {
        record_transmission_error();
        return ESP_ERR_INVALID_SIZE;
    }

    const uint16_t crc = crc16_ccitt_false(
        (const uint8_t *)&packet.bytes[1], (size_t)payload_length - 1);
    const int frame_length = snprintf(
        &packet.bytes[payload_length],
        sizeof(packet.bytes) - (size_t)payload_length, "*%04X\n", crc);
    if (frame_length < 0) {
        record_transmission_error();
        return ESP_FAIL;
    }
    packet.length = (uint16_t)(payload_length + frame_length);

    if (xQueueSend(s_tx_queue, &packet, 0) != pdTRUE) {
        record_transmission_error();
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}
