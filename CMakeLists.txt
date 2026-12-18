cmake_minimum_required(VERSION 3.16)

# Build-time site overlay baked into the image: "bench", "lab", "herc-hotel" or empty (see config/<site>.yaml).
set(HH_SITE "" CACHE STRING "Site overlay name baked into the default configuration")

# Our components (app, bsp) and everything vendored (third_party/*) live beside main/.
set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/app"
    "${CMAKE_CURRENT_LIST_DIR}/bsp"
    "${CMAKE_CURRENT_LIST_DIR}/third_party")

# ROS stack: Pico-ROS, zenoh-pico and Micro-CDR come from the picoros-espidf-component submodule at
# third_party/picoros (repository root = the ESP-IDF component `picoros`; see third_party/VENDOR.md and
# docs/ROS_TRANSPORT.md). IDF finds it through the third_party entry above.
set(HH_PICOROS "${CMAKE_CURRENT_LIST_DIR}/third_party/picoros")
if(NOT EXISTS "${HH_PICOROS}/CMakeLists.txt"
   OR NOT EXISTS "${HH_PICOROS}/picoros/thirdparty/zenoh-pico/CMakeLists.txt")
    message(FATAL_ERROR "Pico-ROS submodule missing: run `git submodule update --init --recursive`")
endif()
set(PICOROS_USER_TYPE_FILE "hh_ros_types.h")
set(PICOROS_USER_TYPE_INCLUDE_DIRS "${CMAKE_CURRENT_LIST_DIR}/third_party/hh_ros_types/include")
set(PICOROS_ZENOH_LOG INFO)
# zenoh-pico feature set (generated into build/zenoh_pico_config/include/zenoh-pico/config.h). TCP client only,
# lease 60 s x 2 to match rmw_zenohd, 2 KiB batches/fragments, 20 ms idle read sleep. bsp_zenoh.c asserts the lease.
set(PICOROS_ZENOH_CMAKE_ARGS
    -DZ_FEATURE_MULTI_THREAD=1
    -DZ_FEATURE_LINK_TCP=1
    -DZ_FEATURE_LINK_UDP_UNICAST=0
    -DZ_FEATURE_LINK_UDP_MULTICAST=0
    -DZ_FEATURE_MULTICAST_TRANSPORT=0
    -DZ_FEATURE_SCOUTING=0
    -DZ_FEATURE_LINK_SERIAL=0
    -DZ_FEATURE_RAWETH_TRANSPORT=0
    -DZ_FEATURE_PUBLICATION=1
    -DZ_FEATURE_SUBSCRIPTION=1
    -DZ_FEATURE_LIVELINESS=1
    -DZ_FEATURE_INTEREST=1
    -DZ_FEATURE_AUTO_RECONNECT=1
    -DZ_FEATURE_QUERY=1
    -DZ_FEATURE_QUERYABLE=1
    -DZ_FEATURE_MATCHING=0
    -DZ_FEATURE_ADVANCED_PUBLICATION=0
    -DZ_FEATURE_ADVANCED_SUBSCRIPTION=0
    -DZ_TRANSPORT_LEASE=60000
    -DZ_TRANSPORT_LEASE_EXPIRE_FACTOR=2
    -DBATCH_UNICAST_SIZE=2048
    -DFRAG_MAX_SIZE=2048
    -DZ_RUNTIME_IDLE_READ_TASK_SLEEP=20)

# Optional per-site IDF settings (config/<site>.sdkconfig), e.g. the chip revision of that site's board.
# sdkconfig lives in the build directory so builds for different sites do not share one.
set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
if(HH_SITE AND EXISTS "${CMAKE_CURRENT_LIST_DIR}/config/${HH_SITE}.sdkconfig")
    list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/config/${HH_SITE}.sdkconfig")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# Firmware identity: git describe plus the site suffix, limited by esp_app_desc_t.version (32 bytes).
execute_process(
    COMMAND git describe --always --dirty --tags
    WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}"
    OUTPUT_VARIABLE HH_GIT_DESC
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)
if(NOT HH_GIT_DESC)
    set(HH_GIT_DESC "nogit")
endif()
if(HH_SITE)
    set(PROJECT_VER "${HH_GIT_DESC}-${HH_SITE}")
else()
    set(PROJECT_VER "${HH_GIT_DESC}")
endif()
string(LENGTH "${PROJECT_VER}" HH_VER_LEN)
if(HH_VER_LEN GREATER 31)
    message(FATAL_ERROR "PROJECT_VER '${PROJECT_VER}' is longer than 31 characters")
endif()

project(hotel_monitor_fw)

# Legacy compatibility patch: the locked esp_ipa generator mishandles paths containing spaces.
execute_process(
    COMMAND "${PYTHON}" "${CMAKE_CURRENT_LIST_DIR}/tools/patch_esp_ipa_paths.py"
            "${CMAKE_CURRENT_LIST_DIR}/managed_components/espressif__esp_ipa/tools/config/esp_ipa_config.py"
    RESULT_VARIABLE IPA_PATH_PATCH_RESULT
)
if(NOT IPA_PATH_PATCH_RESULT EQUAL 0)
    message(FATAL_ERROR "esp_ipa path compatibility patch failed")
endif()
