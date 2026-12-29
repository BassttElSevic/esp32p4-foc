idf_component_register(SRCS "main.c" "controller.c"
    INCLUDE_DIRS "." "../../balance-stand/main"
    REQUIRES p4_devices esp_timer esp_driver_gpio esp_hw_support)
