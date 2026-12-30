#include <string.h>
#include "packet.h"

uint16_t packet_crc16(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFF;
    while(len--){
        crc ^= (uint16_t)(*data++ << 8);
        for(int i = 0; i < 8; i++){
            crc = (uint16_t)((crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1);
        }
    }
    return crc;
}

uint32_t packet_encode(uint8_t type, const void *data, uint32_t len, uint8_t *out)
{
    uint8_t raw[PACKET_MAX_PAYLOAD + 3];
    if(len > PACKET_MAX_PAYLOAD) len = PACKET_MAX_PAYLOAD;

    raw[0] = type;
    if(len > 0) memcpy(raw + 1, data, len);
    uint32_t n = len + 1;
    const uint16_t crc = packet_crc16(raw, n);
    raw[n++] = (uint8_t)(crc >> 8);
    raw[n++] = (uint8_t)(crc & 0xFF);

    //COBS. raw is shorter than 254 bytes, so a block never needs to be split.
    uint32_t code = 0;
    uint32_t w = 1;
    for(uint32_t i = 0; i < n; i++){
        if(raw[i] != 0){
            out[w++] = raw[i];
        }else{
            out[code] = (uint8_t)(w - code);
            code = w++;
        }
    }
    out[code] = (uint8_t)(w - code);
    out[w++] = 0;
    return w;
}
