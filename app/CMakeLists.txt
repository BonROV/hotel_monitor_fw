# Portable application logic. Builds as an ESP-IDF component or as a plain CMake library for host tests.
set(HH_APP_SRCS
    types.c config_schema.c config_yaml.c names.c ads_sched.c
    json.c status.c cmd_parse.c selftest.c snapshot.c leak.c rate.c telemetry_json.c serial_framer.c bender.c led_logic.c led_json.c ros_encode.c cdr_cmd.c ads1115.c)

if(ESP_PLATFORM)
    idf_component_register(SRCS ${HH_APP_SRCS} INCLUDE_DIRS include PRIV_INCLUDE_DIRS . REQUIRES libyaml json picoros hh_ros_types)
    target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror -Wconversion -Wshadow -Wvla -Wno-format-truncation)
else()
    add_library(hh_app STATIC ${HH_APP_SRCS})
    target_include_directories(hh_app PUBLIC include PRIVATE .)
    target_link_libraries(hh_app PUBLIC libyaml cjson picoros_serdes microcdr hh_ros_types hh_warnings)
endif()
