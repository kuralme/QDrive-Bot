#ifndef UART_LINK_H
#define UART_LINK_H

#include <stdint.h>

#include "esp_err.h"

typedef enum
{
    UART_COMMAND_VELOCITY,
    UART_COMMAND_RESET
} uart_command_type_t;

typedef struct
{
    uart_command_type_t type;
    float linear_x;
    float angular_z;
} uart_command_t;

typedef struct
{
    int32_t status;
    float x;
    float y;
    float yaw;
    float linear_x;
    float angular_z;
} uart_telemetry_t;

typedef void (*uart_command_handler_t)(const uart_command_t *command, void *context);

esp_err_t uart_link_init(void);
esp_err_t uart_link_poll(uart_command_handler_t handler, void *context);
esp_err_t uart_link_send_telemetry(const uart_telemetry_t *telemetry);
esp_err_t uart_link_send_reset_ack(void);

#endif
