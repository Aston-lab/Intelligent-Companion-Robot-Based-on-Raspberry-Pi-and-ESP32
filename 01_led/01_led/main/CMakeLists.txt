idf_component_register(
    SRCS "main.c"
    REQUIRES BSP esp_wifi esp_http_client nvs_flash esp_event esp_netif json
)
