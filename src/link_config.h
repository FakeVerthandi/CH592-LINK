#ifndef CH592_LINK_CONFIG_H
#define CH592_LINK_CONFIG_H

/* Single source of truth for firmware version reported over USB DAP and BLE INFO. */
#define LINK_FW_VER_MAJOR  0u
#define LINK_FW_VER_MINOR  6u
#define LINK_FW_VER_PATCH  3u
#define LINK_BLE_PROTO_VER 2u

/* BLE ATT frame and streaming bounds (BLE_BUFF_MAX_LEN 516 -> ATT MTU 512 -> max value 509B). */
#define LINK_BLE_WIDE_FRAME       139u
#define LINK_BLE_MAX_ATT_VALUE    509u
#define LINK_BLE_STREAM_BLOCK_MAX 12288u

/* 1 = CH592 hardware SPI0 + GPIO hybrid SWD (PA13=SCK, PA15=DIO 2-wire or PA14+PA15 3-wire);
 * 0 = original pure software GPIO SWD on PA4(DIO)/PA5(SCK). */
#ifndef CONFIG_SWD_HW_SPI
#define CONFIG_SWD_HW_SPI 1
#endif

/* 1 = 2-wire half-duplex on PA13(SCK) + PA15(MISO/SDX), no resistor or PA14 needed;
 * 0 = 3-wire PA13(SCK) + PA14(MOSI) + PA15(MISO) tied to SWDIO (330-470 ohm on PA14). */
#ifndef CONFIG_SWD_HW_SPI_2WIRE
#define CONFIG_SWD_HW_SPI_2WIRE 1
#endif

/* Mode 0 rising-edge SPI0 RX captures ACK[2] on clock 12 and DATA[0..30] on clocks 13..43,
 * leaving DATA[31] stable on SWDIO right after clock 43 falling edge. */
#ifndef CONFIG_SWD_SPI_RX_SHIFT1
#define CONFIG_SWD_SPI_RX_SHIFT1 1
#endif

#if CONFIG_SWD_HW_SPI
#define LINK_DAP_FW_VER_STR "0.6.3-spi"
#else
#define LINK_DAP_FW_VER_STR "0.6.3-gpio"
#endif

#endif
