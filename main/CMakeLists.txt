idf_component_register(
    SRCS "main.c" "i2c_bus.c" "mpu6050.c" "spl06.c" "stair.c" "ble_svc.c"
    INCLUDE_DIRS "."
    REQUIRES driver nvs_flash bt esp_adc
)
