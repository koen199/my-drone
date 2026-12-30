#ifndef SERIAL_H
#define SERIAL_H

#include <stdint.h>

#define SERIAL_BAUD_RATE 921600U

//Packet types, decoded by tools/serial_monitor.py
#define SERIAL_TYPE_LOG  1U
#define SERIAL_TYPE_TEXT 2U   //printf output

//Call after BSP_COM_Init and before the first printf. Returns 0, or -1 on a HAL error.
int serial_init(void);

//Queues one packet of at most PACKET_MAX_PAYLOAD bytes. Never blocks: dropped when the buffer is full.
void serial_send(uint8_t type, const void *data, uint32_t len);

//Starts sending the queued bytes. Call repeatedly from the main loop.
void serial_flush(void);

//Waits until everything is sent. Needs interrupts enabled.
void serial_flush_blocking(uint32_t timeout_ms);

#endif
