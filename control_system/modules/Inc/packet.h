#ifndef PACKET_H
#define PACKET_H

#include <stdint.h>

//Raw packet: type (1 byte), payload, CRC-16 (big-endian). COBS encoded, ended by 0x00.
#define PACKET_MAX_PAYLOAD 240
#define PACKET_MAX_ENCODED (PACKET_MAX_PAYLOAD + 5)

//CRC-16/CCITT-FALSE
uint16_t packet_crc16(const uint8_t *data, uint32_t len);

//out: at least PACKET_MAX_ENCODED bytes. A payload longer than PACKET_MAX_PAYLOAD is cut off.
//Returns the number of bytes written, including the final 0x00.
uint32_t packet_encode(uint8_t type, const void *data, uint32_t len, uint8_t *out);

#endif
