# The on-board DVP camera server (Korvo-1 only) is always required here so its
# public include dir is propagated to main.c.  main.c guards the actual camera
# bring-up on CONFIG_FEA_CAMERA, so the coreboard build stays lean — the
# camera_server component compiles to an empty translation unit and its camera
# drivers are dropped by the linker's garbage collection.
idf_component_register(
    SRCS "main.c"
    REQUIRES "flasher_net" "esp-serial-flasher" "led_state" "nvs_flash" "camera_server"
)
