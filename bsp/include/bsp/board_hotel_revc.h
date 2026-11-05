/* Hotel rev-c carrier on a Waveshare ESP32-P4-Nano: pin assignments confirmed from the PCB netlist.
 */
#ifndef BSP_BOARD_HOTEL_REVC_H
#define BSP_BOARD_HOTEL_REVC_H

#define BOARD_I2C_PORT     1
#define BOARD_I2C_SDA_GPIO 4
#define BOARD_I2C_SCL_GPIO 5

#define BOARD_UART_J5_PORT    1
#define BOARD_UART_J5_RX_GPIO 22 /* J5 is receive-only; no TX pin is wired */

#define BOARD_RING_DATA_GPIO 3  /* J6 via SN74AHCT1G125 */
#define BOARD_NAV_PORT_GPIO  25 /* J7 port LED sink, active-low */
#define BOARD_NAV_STBD_GPIO  26 /* J7 starboard LED sink, active-low */

#define BOARD_ETH_PHY_ADDR     1
#define BOARD_ETH_PHY_RST_GPIO 51
#define BOARD_ETH_MDC_GPIO     31
#define BOARD_ETH_MDIO_GPIO    52

#endif
