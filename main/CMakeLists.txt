# HH_SITE (top-level cache variable) selects the embedded site overlay config/<site>.yaml; empty means none.
if(HH_SITE)
    set(HH_SITE_NAME "${HH_SITE}")
    set(HH_SITE_SRC "${CMAKE_CURRENT_LIST_DIR}/../config/${HH_SITE}.yaml")
    if(NOT EXISTS "${HH_SITE_SRC}")
        message(FATAL_ERROR "No site overlay ${HH_SITE_SRC}")
    endif()
    configure_file("${HH_SITE_SRC}" "${CMAKE_BINARY_DIR}/site.yaml" COPYONLY)
else()
    set(HH_SITE_NAME "none")
    file(WRITE "${CMAKE_BINARY_DIR}/site.yaml" "")
endif()

idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES app bsp esp_event esp_netif esp_app_format
    EMBED_TXTFILES "../config/default.yaml" "${CMAKE_BINARY_DIR}/site.yaml" "index.html"
)
target_compile_definitions(${COMPONENT_LIB} PRIVATE HH_SITE_NAME="${HH_SITE_NAME}")
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror -Wshadow -Wvla -Wno-format-truncation -fstack-usage)
