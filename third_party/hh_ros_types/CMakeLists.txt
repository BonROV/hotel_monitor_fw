# Generated Pico-ROS type tables (include/hh_ros_types.h) for the hotel firmware's ROS messages.
# Regenerate with tools/gen_ros_types.sh (runs the Pico-ROS type generator inside the Lyrical container and
# cross-checks every RIHS01 hash against the installed ROS type descriptions). Never edit the header by hand.
if(ESP_PLATFORM)
    idf_component_register(INCLUDE_DIRS include)
else()
    add_library(hh_ros_types INTERFACE)
    target_include_directories(hh_ros_types INTERFACE include)
endif()
