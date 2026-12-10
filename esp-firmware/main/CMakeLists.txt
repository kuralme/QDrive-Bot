idf_component_register(
    SRCS "main.c" "uart_link.c" "odometry.c" "motor_driver.c" "pid.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_uart esp_driver_gpio esp_driver_ledc esp_timer esp_system freertos
)
