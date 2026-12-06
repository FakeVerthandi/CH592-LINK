#ifndef LINK_BLE_PROGRAMMER_H
#define LINK_BLE_PROGRAMMER_H

#include <stdint.h>

/* Main-loop only except disconnect(), which only posts cancellation. */
void link_ble_programmer_init(void);
uint8_t link_ble_programmer_start(const uint8_t *body, uint16_t len);
void link_ble_programmer_poll(void);
uint8_t link_ble_programmer_response(uint8_t *body, uint16_t *len);
void link_ble_programmer_disconnect(void);
void link_ble_programmer_stream_rx(uint8_t block_id, uint8_t flags, uint16_t offset,
                                   const uint8_t *data, uint16_t len);
void link_ble_programmer_get_stream_stats(uint32_t *blocks, uint16_t *retries,
                                          uint16_t *drops, uint8_t *last_err);

/* TMOS monotonic clock supplied by the transport. */
uint32_t link_ble_now_ms(void);

#endif
