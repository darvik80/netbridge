idf_component_register(
    SRCS "main.cpp"
    INCLUDE_DIRS "."
    REQUIRES netbridge_esp32 esp_netif esp_event esp_http_client
)
