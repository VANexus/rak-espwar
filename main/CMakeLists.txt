idf_component_register(
    SRCS
        "main.cpp"
        "hal/servo_driver.cpp"
        "hal/nvs_store.cpp"
        "hal/ble_transport.cpp"
    INCLUDE_DIRS "."
    REQUIRES bt nvs_flash esp_driver_mcpwm esp_timer
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -std=gnu++26
    -Wall
    -Wextra
)
