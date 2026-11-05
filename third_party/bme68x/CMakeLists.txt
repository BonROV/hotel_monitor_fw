# Bosch BME68x SensorAPI v4.4.8 (BSD-3-Clause), vendored unmodified. Glue code is bsp/sampler.c.
idf_component_register(SRCS bme68x.c INCLUDE_DIRS .)
target_compile_options(${COMPONENT_LIB} PRIVATE -w)
