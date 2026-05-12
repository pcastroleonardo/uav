idf_component_register(
    SRCS
        "main.c"
        "src/motion_sensor.c"

    INCLUDE_DIRS
        "."
        "include"

    REQUIRES
        esp_driver_i2c
        esp_driver_gpio
        esp_timer
)

target_link_libraries(${COMPONENT_LIB} INTERFACE m)