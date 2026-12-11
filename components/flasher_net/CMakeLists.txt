idf_component_register(
    SRCS "main/flasher_net.c" "main/framebuffer.c" "main/device_identity.c"
         "main/system_update.c"
    INCLUDE_DIRS "main"
    REQUIRES "esp_eth" "esp_wifi" "esp_http_server" "esp_netif" "log"
             "esp_hw_support" "esp_psram" "network_provisioning" "nvs_flash"
             "led_state" "app_update" "esp_app_format"
    PRIV_REQUIRES "camera_server"
)
