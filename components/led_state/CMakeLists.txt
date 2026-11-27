idf_component_register(
    SRCS "main/led_state.c"
    INCLUDE_DIRS "include"
    REQUIRES "driver" "led_strip" "esp_system"
)
