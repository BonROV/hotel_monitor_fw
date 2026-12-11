# libyaml 0.2.5 (MIT), vendored unmodified. Built as an ESP-IDF component or a plain CMake library.
set(LIBYAML_SRCS
    upstream/src/api.c upstream/src/dumper.c upstream/src/emitter.c upstream/src/loader.c
    upstream/src/parser.c upstream/src/reader.c upstream/src/scanner.c upstream/src/writer.c)
set(LIBYAML_DEFS
    YAML_DECLARE_STATIC YAML_VERSION_MAJOR=0 YAML_VERSION_MINOR=2 YAML_VERSION_PATCH=5
    YAML_VERSION_STRING="0.2.5")

if(ESP_PLATFORM)
    idf_component_register(SRCS ${LIBYAML_SRCS} INCLUDE_DIRS upstream/include PRIV_INCLUDE_DIRS upstream/src)
    target_compile_definitions(${COMPONENT_LIB} PUBLIC ${LIBYAML_DEFS})
    target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-unused-value -Wno-unused-but-set-variable)
else()
    add_library(libyaml STATIC ${LIBYAML_SRCS})
    target_include_directories(libyaml PUBLIC upstream/include PRIVATE upstream/src)
    target_compile_definitions(libyaml PUBLIC ${LIBYAML_DEFS})
    # strdup is POSIX, not C11: glibc hides it under -std=c11 unless asked (GCC 14+ makes that an error)
    target_compile_definitions(libyaml PRIVATE _POSIX_C_SOURCE=200809L)
endif()
