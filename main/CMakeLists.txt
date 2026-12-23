idf_component_register(
    SRCS "main.c" "i2c_bus.c" "icm42688.c" "hxy_icm42688.c" "bmp581.c" "mpu6050.c" "spl06.c" "stair.c" "attitude.c" "ble_svc.c" "ota_ble.c"
    INCLUDE_DIRS "."
    REQUIRES driver nvs_flash bt esp_adc
    PRIV_REQUIRES app_update
)

# 两套硬件开关：默认新件（ICM-42688-P + BMP-581）。
# 编旧件：idf.py -DUSE_ICM42688=0 -DUSE_BMP581=0 build
# 注意 -D 只进 CMake 缓存，必须显式转成 C 宏，否则 main.c 里 #ifndef 永远走默认值。
if(DEFINED USE_ICM42688)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE "USE_ICM42688=${USE_ICM42688}")
endif()
if(DEFINED USE_BMP581)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE "USE_BMP581=${USE_BMP581}")
endif()

# VOFA+ 数据固件：idf.py -B build-vofa -DVOFA_OUTPUT=1 build
if(DEFINED VOFA_OUTPUT)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE "VOFA_OUTPUT=${VOFA_OUTPUT}")
endif()
if(VOFA_KALMAN)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE VOFA_KALMAN=1)
endif()
