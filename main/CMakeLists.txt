idf_component_register(
    SRCS "main.c"
    REQUIRES "flasher_net" "esp-serial-flasher" "led_state" "nvs_flash"
)
