/* Waveshare ESP32-P4-Nano on the Hotel rev-c carrier: camera on the Nano's MIPI-CSI connector.
 * SCCB (sensor I2C) is on the Nano's I2C0 pins; reset, power-down and XCLK are not wired. */
#pragma once

#include "sdkconfig.h"

#if CONFIG_EXAMPLE_ENABLE_MIPI_CSI_CAM_SENSOR
#define EXAMPLE_MIPI_CSI_SCCB_I2C_SCL_PIN     8
#define EXAMPLE_MIPI_CSI_SCCB_I2C_SDA_PIN     7
#define EXAMPLE_MIPI_CSI_CAM_SENSOR_RESET_PIN -1
#define EXAMPLE_MIPI_CSI_CAM_SENSOR_PWDN_PIN  -1
#define EXAMPLE_MIPI_CSI_XCLK_PIN             -1
#endif
