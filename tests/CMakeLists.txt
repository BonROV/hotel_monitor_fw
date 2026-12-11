# Host test build: cmake -S tests -B build-host -G Ninja && cmake --build build-host && ctest --test-dir build-host
cmake_minimum_required(VERSION 3.16)
project(hotel_monitor_fw_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# Apple clang's ASan runtime hangs at startup on this macOS (Darwin 25.6); use Homebrew LLVM for ASan runs.
option(HH_ASAN "Build host tests with AddressSanitizer" OFF)
option(HH_UBSAN "Build host tests with UndefinedBehaviorSanitizer" ON)

set(HH_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")

add_library(unity STATIC "${HH_ROOT}/third_party/unity/unity.c")
target_include_directories(unity PUBLIC "${HH_ROOT}/third_party/unity")
target_compile_definitions(unity PUBLIC UNITY_INCLUDE_DOUBLE)

# Project code gets strict warnings; vendored code (third_party/) does not.
add_library(hh_warnings INTERFACE)
target_compile_options(hh_warnings INTERFACE -Wall -Wextra -Werror -Wconversion -Wshadow -Wvla)
set(HH_SAN "")
if(HH_ASAN)
    list(APPEND HH_SAN address)
endif()
if(HH_UBSAN)
    list(APPEND HH_SAN undefined)
endif()
if(HH_SAN)
    list(JOIN HH_SAN "," HH_SAN_FLAG)
    target_compile_options(hh_warnings INTERFACE -fsanitize=${HH_SAN_FLAG} -fno-omit-frame-pointer)
    target_link_options(hh_warnings INTERFACE -fsanitize=${HH_SAN_FLAG})
endif()

add_subdirectory("${HH_ROOT}/third_party/libyaml" libyaml)
add_subdirectory("${HH_ROOT}/third_party/hh_ros_types" hh_ros_types)
include(picoros_host.cmake) # microcdr + picoros_serdes from the Pico-ROS submodule

# cJSON exactly as ESP-IDF ships it (components/json), so host tests exercise the same parser.
if(NOT DEFINED ENV{IDF_PATH})
    set(ENV{IDF_PATH} "$ENV{HOME}/esp/esp-idf-v5.5.1")
endif()
add_library(cjson STATIC "$ENV{IDF_PATH}/components/json/cJSON/cJSON.c")
target_include_directories(cjson PUBLIC "$ENV{IDF_PATH}/components/json/cJSON")
add_subdirectory("${HH_ROOT}/app" app)

enable_testing()

function(hh_add_test name)
    add_executable(${name} ${ARGN})
    target_link_libraries(${name} PRIVATE unity hh_app hh_warnings m) # libm is separate on Linux
    target_compile_definitions(${name} PRIVATE HH_CONFIG_DIR="${HH_ROOT}/config"
                                               HH_ROS_GOLDEN_DIR="${HH_ROOT}/tests/golden")
    add_test(NAME ${name} COMMAND ${name})
endfunction()

hh_add_test(test_smoke test_smoke.c)
hh_add_test(test_config_load test_config_load.c)
hh_add_test(test_config_validate test_config_validate.c)
hh_add_test(test_names_ads test_names_ads.c)
hh_add_test(test_status_cmd test_status_cmd.c)
hh_add_test(test_sampling test_sampling.c)
hh_add_test(test_serial_led test_serial_led.c)
hh_add_test(test_ros_encode test_ros_encode.c)
hh_add_test(test_golden_cdr test_golden_cdr.c)
hh_add_test(test_cdr_decode test_cdr_decode.c)
hh_add_test(test_bender test_bender.c)
target_compile_definitions(test_ros_encode PRIVATE _GNU_SOURCE)
target_compile_definitions(test_bender PRIVATE _GNU_SOURCE)
