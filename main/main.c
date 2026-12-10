#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_task_wdt.h"

#include "uart_link.h"
#include "motor_driver.h"
#include "odometry.h"
#include "pid.h"
#include "common.h"

#define TAG "QDRIVE_ESP"

enum
{
    MS_PER_SEC = 1000,
    US_PER_SEC = 1000000,
    STALL_THRESHOLD_MS = 200,
    MIN_VALID_PWM = 45,
    CMD_VEL_TIMEOUT_MS = 500,
    TELEMETRY_PERIOD_MS = 50,
    WATCHDOG_TIMEOUT_MS = 5000,
    UART_TASK_STACK_SIZE = 4096,
    UART_TASK_PRIORITY = 5
};

typedef enum
{
    SYSTEM_OK = 0,
    SYSTEM_FAULT_STALL,
    SYSTEM_FAULT_WATCHDOG
} system_status_t;

#define FILTER_ALPHA 0.5F
#define STALL_TICKS (STALL_THRESHOLD_MS / 20)
#define MIN_VALID_VEL 0.001F
static const uint64_t kpid_tim_us = PID_TS * US_PER_SEC;

typedef struct
{
    /* The timer callback owns PID and filter state; only command/status cross tasks. */
    PID_t pid_l;
    PID_t pid_r;
    system_status_t status;
    int64_t last_cmd_time;
    int stall_counter;
    bool first_cmd_received;
    bool reset_requested;
    float command_setpoint_l;
    float command_setpoint_r;
    float filtered_vel_l;
    float filtered_vel_r;
    portMUX_TYPE mux;
} robot_manager_t;

static robot_manager_t q_bot = {
    .status = SYSTEM_OK,
    .last_cmd_time = 0,
    .stall_counter = 0,
    .first_cmd_received = false,
    .reset_requested = false,
    .command_setpoint_l = 0.0F,
    .command_setpoint_r = 0.0F,
    .filtered_vel_l = 0.0F,
    .filtered_vel_r = 0.0F,
    .mux = portMUX_INITIALIZER_UNLOCKED,
};

static void pid_timer_cb(void *arg __attribute__((unused)))
{
    robot_state_t state;
    update_robot_state();
    get_robot_state(&state);

    bool reset_requested;
    bool first_cmd_received;
    int64_t last_cmd_time;
    float command_setpoint_l;
    float command_setpoint_r;
    system_status_t status;

    /* Snapshot cross-task inputs, then do control work without holding the spinlock. */
    portENTER_CRITICAL(&q_bot.mux);
    reset_requested = q_bot.reset_requested;
    q_bot.reset_requested = false;
    if (reset_requested)
    {
        q_bot.status = SYSTEM_OK;
    }
    status = q_bot.status;
    first_cmd_received = q_bot.first_cmd_received;
    last_cmd_time = q_bot.last_cmd_time;
    command_setpoint_l = q_bot.command_setpoint_l;
    command_setpoint_r = q_bot.command_setpoint_r;
    portEXIT_CRITICAL(&q_bot.mux);

    if (reset_requested)
    {
        q_bot.stall_counter = 0;
        q_bot.filtered_vel_l = 0.0F;
        q_bot.filtered_vel_r = 0.0F;
        pid_reset(&q_bot.pid_l);
        pid_reset(&q_bot.pid_r);
    }

    if (status != SYSTEM_OK || !first_cmd_received)
    {
        set_motor_speeds(0, 0);
        return;
    }

    /* Smooth encoder jitter before feeding measured wheel speeds to the PIDs. */
    q_bot.filtered_vel_l = (FILTER_ALPHA * state.vel_l) +
                           (1.0F - FILTER_ALPHA) * q_bot.filtered_vel_l;
    q_bot.filtered_vel_r = (FILTER_ALPHA * state.vel_r) +
                           (1.0F - FILTER_ALPHA) * q_bot.filtered_vel_r;

    const int64_t now_ms = esp_timer_get_time() / MS_PER_SEC;
    if (now_ms - last_cmd_time > CMD_VEL_TIMEOUT_MS)
    {
        /* Stop on stale commands and clear controller history once. */
        if (q_bot.pid_l.setpoint != 0.0F || q_bot.pid_r.setpoint != 0.0F)
        {
            pid_reset(&q_bot.pid_l);
            pid_reset(&q_bot.pid_r);
        }
        set_motor_speeds(0, 0);
        return;
    }

    q_bot.pid_l.setpoint = command_setpoint_l;
    q_bot.pid_r.setpoint = command_setpoint_r;

    /* Check commanded motor output against encoder motion for stall detection. */
    const int out_l = pid_compute(&q_bot.pid_l, q_bot.filtered_vel_l);
    const int out_r = pid_compute(&q_bot.pid_r, q_bot.filtered_vel_r);
    const bool motor_stuck =
        (abs(out_l) > MIN_VALID_PWM && fabsf(state.vel_l) < MIN_VALID_VEL) ||
        (abs(out_r) > MIN_VALID_PWM && fabsf(state.vel_r) < MIN_VALID_VEL);
    q_bot.stall_counter = motor_stuck ? q_bot.stall_counter + 1 : 0;

    if (q_bot.stall_counter > STALL_TICKS)
    {
        portENTER_CRITICAL(&q_bot.mux);
        q_bot.status = SYSTEM_FAULT_STALL;
        portEXIT_CRITICAL(&q_bot.mux);
        set_motor_speeds(0, 0);
        return;
    }

    set_motor_speeds(apply_deadzone(out_l), apply_deadzone(out_r));
}

static void controller_init(void)
{
    pid_init(&q_bot.pid_l, (PID_t){.kp = PID_KP_DEFAULT, .ki = PID_KI_DEFAULT,
                                   .kd = PID_KD_DEFAULT, .kff = PID_KFF_DEFAULT});
    pid_init(&q_bot.pid_r, (PID_t){.kp = PID_KP_DEFAULT, .ki = PID_KI_DEFAULT,
                                   .kd = PID_KD_DEFAULT, .kff = PID_KFF_DEFAULT});

    const esp_timer_create_args_t timer_args = {
        .callback = pid_timer_cb,
        .name = "pid_control_loop",
    };
    esp_timer_handle_t timer = NULL;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));
    /* PID work runs in the esp_timer task; its CPU affinity is set by ESP-IDF config. */
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, kpid_tim_us));
}

static void handle_uart_command(const uart_command_t *command, void *context __attribute__((unused)))
{
    if (command->type == UART_COMMAND_RESET)
    {
        portENTER_CRITICAL(&q_bot.mux);
        q_bot.reset_requested = true;
        q_bot.first_cmd_received = false;
        q_bot.last_cmd_time = 0;
        q_bot.command_setpoint_l = 0.0F;
        q_bot.command_setpoint_r = 0.0F;
        portEXIT_CRITICAL(&q_bot.mux);
        ESP_ERROR_CHECK(uart_link_send_reset_ack());
        return;
    }

    portENTER_CRITICAL(&q_bot.mux);
    q_bot.last_cmd_time = esp_timer_get_time() / MS_PER_SEC;
    q_bot.first_cmd_received = true;
    q_bot.command_setpoint_l = command->linear_x -
                               (command->angular_z * WHEEL_SEPERATION);
    q_bot.command_setpoint_r = command->linear_x +
                               (command->angular_z * WHEEL_SEPERATION);
    portEXIT_CRITICAL(&q_bot.mux);
}

static void uart_task(void *arg __attribute__((unused)))
{
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    TickType_t last_wake_time = xTaskGetTickCount();

    while (true)
    {
        ESP_ERROR_CHECK(uart_link_poll(handle_uart_command, NULL));

        robot_state_t state;
        get_robot_state(&state);

        portENTER_CRITICAL(&q_bot.mux);
        const system_status_t status = q_bot.status;
        portEXIT_CRITICAL(&q_bot.mux);

        const float linear_x = (state.vel_r + state.vel_l) / HALF_DIVISOR;
        const float angular_z = (state.vel_r - state.vel_l) / WHEEL_BASE;
        const uart_telemetry_t telemetry = {
            .status = (int32_t)status,
            .x = state.x,
            .y = state.y,
            .yaw = state.theta,
            .linear_x = linear_x,
            .angular_z = angular_z,
        };
        const esp_err_t tx_err = uart_link_send_telemetry(&telemetry);
        if (tx_err != ESP_OK)
        {
            ESP_LOGW(TAG, "Telemetry TX failed (%s); continuing loop", esp_err_to_name(tx_err));
        }

        ESP_ERROR_CHECK(esp_task_wdt_reset());
        /* Keep the 20 Hz schedule anchored to the prior wake time, not work duration. */
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(TELEMETRY_PERIOD_MS));
    }
}

void app_main(void)
{
    const esp_task_wdt_config_t twdt_config = {
        .timeout_ms = WATCHDOG_TIMEOUT_MS,
        .idle_core_mask = (1 << 0) | (1 << 1), // Watch idle tasks on both cores
        .trigger_panic = true,                 // RESET the ESP32 if a task hangs
    };
    ESP_ERROR_CHECK(esp_task_wdt_reconfigure(&twdt_config));

    ESP_ERROR_CHECK(uart_link_init());
    configure_motors();
    configure_encoders();
    controller_init();

    static StaticTask_t s_uart_task_tcb;
    static StackType_t s_uart_task_stack[UART_TASK_STACK_SIZE];

    const TaskHandle_t uart_task_handle = xTaskCreateStaticPinnedToCore(
        uart_task,
        "uart2_task",
        UART_TASK_STACK_SIZE,
        NULL,
        UART_TASK_PRIORITY,
        s_uart_task_stack,
        &s_uart_task_tcb,
        1);  // Keep UART I/O on APP_CPU; the configured esp_timer task runs on CPU0.

    if (uart_task_handle == NULL)
    {
        ESP_LOGE(TAG, "Failed to create static UART2 communication task");
        ESP_ERROR_CHECK(ESP_FAIL);
    }
}
