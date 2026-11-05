# esp-video example component, trimmed to the MIPI-CSI + hardware JPEG path (see Kconfig.projbuild).
idf_component_register(SRCS "example_init_video.c" "example_encoder.c"
                       INCLUDE_DIRS "include"
                       REQUIRES "esp_video")
if(CONFIG_EXAMPLE_SELECT_JPEG_HW_DRIVER)
    idf_component_optional_requires(PRIVATE "esp_driver_jpeg")
endif()
