idf_component_register(
    SRCS "main.cpp"
    INCLUDE_DIRS "."
    LDFRAGMENTS "flight_io.lf"
    REQUIRES driver esp_wifi esp_netif nvs_flash esp_timer esp_adc esp_http_server app_update esp32-camera
)
# 让 Xtensa 字面量池随所属 C++ 函数进入片内指令区，避免跨区 l32r 重定位。
target_compile_options(${COMPONENT_LIB} PRIVATE -mtext-section-literals)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/flight_io.lf")
