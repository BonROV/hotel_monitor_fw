# Host-side Micro-CDR and picoserdes, built from the Pico-ROS checkout nested in the picoros-espidf-component
# submodule (third_party/picoros/picoros) so the host tests encode with exactly the code the firmware ships.
# zenoh-pico is never built on the host.
set(HH_PICOROS "${HH_ROOT}/third_party/picoros/picoros")
if(NOT EXISTS "${HH_PICOROS}/src/picoserdes.c" OR NOT EXISTS "${HH_PICOROS}/thirdparty/Micro-CDR/CMakeLists.txt")
    message(FATAL_ERROR "Pico-ROS submodule missing: run `git submodule update --init --recursive`")
endif()
set(HH_CDR "${HH_PICOROS}/thirdparty/Micro-CDR")

add_library(microcdr STATIC
    "${HH_CDR}/src/c/common.c"
    "${HH_CDR}/src/c/types/basic.c"
    "${HH_CDR}/src/c/types/string.c"
    "${HH_CDR}/src/c/types/array.c"
    "${HH_CDR}/src/c/types/sequence.c")
# ucdr/config.h is Pico-ROS's thirdparty/config copy (little-endian, no version macros).
target_include_directories(microcdr PUBLIC "${HH_CDR}/include" "${HH_PICOROS}/thirdparty/config")

add_library(picoros_serdes STATIC "${HH_PICOROS}/src/picoserdes.c")
target_include_directories(picoros_serdes PUBLIC "${HH_PICOROS}/src")
target_link_libraries(picoros_serdes PUBLIC microcdr hh_ros_types)
target_compile_definitions(picoros_serdes PUBLIC USER_TYPE_FILE="hh_ros_types.h")
target_compile_options(picoros_serdes PRIVATE -Wno-sign-compare)
