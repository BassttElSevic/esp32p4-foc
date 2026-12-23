idf_component_register(
    SRCS "devices.c" "wheel.c" "wheel_math.c" "imu.c" "panel.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_i2c
    PRIV_REQUIRES esp_driver_gpio esp_driver_ledc esp_driver_rmt esp_timer esp_adc
)
