idf_component_register(
    SRCS "main.cpp"
    INCLUDE_DIRS "."
    REQUIRES driver esp_wifi esp_netif nvs_flash esp_timer esp_adc esp_http_server app_update esp32-camera
)
