#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_check.h"
#include "esp_log.h"

#include "uart_link.h"

#define TAG "UART_LINK"

enum
{
    UART_PORT = UART_NUM_2,
    UART_TX_GPIO = 17,
    UART_RX_GPIO = 16,
    UART_BAUD_RATE = 115200,
    UART_RX_BUFFER_SIZE = 1024,
    UART_TX_BUFFER_SIZE = 1024,
    UART_READ_CHUNK_SIZE = 128,
    UART_LINE_SIZE = 96
};

static char s_line[UART_LINE_SIZE];
static size_t s_line_length;
static bool s_discard_line;
static uint32_t s_telemetry_sequence;

static esp_err_t send_line(const char *line, size_t length)
{
    const int written = uart_write_bytes(UART_PORT, line, length);
    if (written < 0 || (size_t)written != length)
    {
        ESP_LOGE(TAG, "UART2 write failed: wrote %d of %u bytes",
                 written, (unsigned)length);
        return ESP_FAIL;
    }
    return ESP_OK;
}

static bool parse_float_field(char **cursor, char terminator, float *value)
{
    char *end = NULL;
    const float parsed = strtof(*cursor, &end);
    if (end == *cursor || !isfinite(parsed) || *end != terminator)
    {
        return false;
    }
    *value = parsed;
    *cursor = end + (terminator == '\0' ? 0 : 1);
    return true;
}

static bool parse_command(const char *line, uart_command_t *command)
{
    if (strcmp(line, "R") == 0)
    {
        command->type = UART_COMMAND_RESET;
        command->linear_x = 0.0F;
        command->angular_z = 0.0F;
        return true;
    }

    if (line[0] != 'C' || line[1] != ',')
    {
        return false;
    }

    char fields[UART_LINE_SIZE];
    const size_t length = strlen(line);
    memcpy(fields, line, length + 1);
    char *cursor = &fields[2];
    command->type = UART_COMMAND_VELOCITY;
    return parse_float_field(&cursor, ',', &command->linear_x) &&
           parse_float_field(&cursor, '\0', &command->angular_z);
}

static esp_err_t handle_line(uart_command_handler_t handler, void *context)
{
    if (s_discard_line)
    {
        s_discard_line = false;
        s_line_length = 0;
        ESP_LOGW(TAG, "Rejected overlong command line");
        // return send_line("E,FORMAT\n", sizeof("E,FORMAT\n") - 1);
    }

    s_line[s_line_length] = '\0';
    if (s_line_length > 0 && s_line[s_line_length - 1] == '\r')
    {
        s_line[--s_line_length] = '\0';
    }

    uart_command_t command;
    if (!parse_command(s_line, &command))
    {
        ESP_LOGW(TAG, "Rejected malformed command line");
        s_line_length = 0;
        // return send_line("E,FORMAT\n", sizeof("E,FORMAT\n") - 1);
    }

    s_line_length = 0;
    handler(&command, context);
    return ESP_OK;
}

esp_err_t uart_link_init(void)
{
    const uart_config_t config = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_RETURN_ON_ERROR(uart_param_config(UART_PORT, &config), TAG, "UART config failed");
    ESP_RETURN_ON_ERROR(
        uart_set_pin(UART_PORT, UART_TX_GPIO, UART_RX_GPIO,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE),
        TAG, "UART pin configuration failed");
    ESP_RETURN_ON_ERROR(
        uart_driver_install(UART_PORT, UART_RX_BUFFER_SIZE, UART_TX_BUFFER_SIZE, 0, NULL, 0),
        TAG, "UART driver installation failed");
    return ESP_OK;
}

esp_err_t uart_link_poll(uart_command_handler_t handler, void *context)
{
    if (handler == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t bytes[UART_READ_CHUNK_SIZE];
    const int received = uart_read_bytes(UART_PORT, bytes, sizeof(bytes), 0);
    if (received < 0)
    {
        ESP_LOGE(TAG, "UART2 read failed: %d", received);
        return ESP_FAIL;
    }

    for (int i = 0; i < received; ++i)
    {
        const char byte = (char)bytes[i];
        if (byte == '\n')
        {
            const esp_err_t err = handle_line(handler, context);
            if (err != ESP_OK)
            {
                return err;
            }
        }
        else if (!s_discard_line)
        {
            if (s_line_length < sizeof(s_line) - 1)
            {
                s_line[s_line_length++] = byte;
            }
            else
            {
                s_discard_line = true;
                s_line_length = 0;
            }
        }
    }
    return ESP_OK;
}

esp_err_t uart_link_send_telemetry(const uart_telemetry_t *telemetry)
{
    if (telemetry == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    char line[UART_LINE_SIZE];
    const int length = snprintf(
        line, sizeof(line), "T,%lu,%ld,%.6f,%.6f,%.6f,%.6f,%.6f\n",
        (unsigned long)s_telemetry_sequence++,
        (long)telemetry->status,
        (double)telemetry->x,
        (double)telemetry->y,
        (double)telemetry->yaw,
        (double)telemetry->linear_x,
        (double)telemetry->angular_z);
    if (length < 0 || (size_t)length >= sizeof(line))
    {
        ESP_LOGE(TAG, "Failed to format telemetry frame");
        return ESP_FAIL;
    }
    return send_line(line, (size_t)length);
}

esp_err_t uart_link_send_reset_ack(void)
{
    return send_line("A,R,OK\n", sizeof("A,R,OK\n") - 1);
}
