idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES esp_timer nvs_flash
)

target_include_directories(__idf_main PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../managed_components/espressif__esp-zigbee-lib/include"
    "${CMAKE_CURRENT_LIST_DIR}/../managed_components/espressif__esp-zigbee-lib/include/compat"
)
