idf_component_register(
    SRCS "main/flasher_net.c"
    INCLUDE_DIRS "main"
    REQUIRES "esp_eth" "esp_http_server" "esp_netif" "log" "esp_hw_support" "esp_psram"
)
