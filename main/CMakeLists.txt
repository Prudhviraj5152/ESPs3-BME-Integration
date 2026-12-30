idf_component_register(
    SRCS "main.c" "bme68x.c" "bsec_vd_air_config.c"
    INCLUDE_DIRS "." "inc"
    REQUIRES esp_driver_i2c esp_driver_uart esp_timer nvs_flash
)

add_prebuilt_library(algobsec "${CMAKE_CURRENT_SOURCE_DIR}/lib/libalgobsec.a")
target_link_libraries(${COMPONENT_LIB} PRIVATE algobsec m)
