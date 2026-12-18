idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES stt_engine sram_pool esp_driver_i2s esp_driver_i2c esp_driver_gpio esp_driver_uart esp_wifi esp_event esp_netif
             nvs_flash app_update esp_timer esp_psram heap esp_partition
)
if("$ENV{EAR_BOARD}" STREQUAL "waveshare-audio")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE EAR_BOARD_WS=1)
endif()
