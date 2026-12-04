idf_component_register(
    SRCS "main/flasher_net.c" "main/framebuffer.c"
    INCLUDE_DIRS "main"
    REQUIRES "esp_eth" "esp_wifi" "esp_http_server" "esp_netif" "log"
             "esp_hw_support" "esp_psram" "network_provisioning" "nvs_flash"
             "led_state"
    PRIV_REQUIRES "camera_server"
)
