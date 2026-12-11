idf_component_register(
    SRCS bsp_gpio.c bsp_time.c bsp_nvs.c bsp_sysinfo.c bsp_wdt.c bsp_config.c bsp_eth.c
         bsp_mqtt.c bsp_ota.c bsp_http.c bsp_labels.c supervisor.c bsp_i2c.c sampler.c mqtt_pub.c serial_rx.c led_ctrl.c bsp_camera.c bsp_zenoh.c
    INCLUDE_DIRS include
    REQUIRES app bme68x lwip esp_event esp_netif esp_eth nvs_flash esp_driver_gpio esp_driver_i2c esp_driver_uart app_update esp_https_ota
             esp_http_server esp_timer esp_app_format esp_partition bootloader_support
    PRIV_REQUIRES json mbedtls espressif__mqtt esp_http_client espressif__led_strip esp_video example_video_common esp_mm picoros hh_ros_types
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror -Wshadow -Wvla -Wno-format-truncation -fstack-usage)
