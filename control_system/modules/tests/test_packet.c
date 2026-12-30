#include <string.h>
#include "unity.h"
#include "packet.h"

static uint8_t out[PACKET_MAX_ENCODED];
static uint8_t raw[PACKET_MAX_ENCODED];
static uint8_t payload[PACKET_MAX_PAYLOAD + 10];

void setUp(void) { memset(out, 0xAA, sizeof(out)); }
void tearDown(void) {}

//Returns the number of decoded bytes. n: without the final 0x00.
static uint32_t cobs_decode(const uint8_t *in, uint32_t n)
{
    uint32_t len = 0;
    uint32_t i = 0;
    while(i < n){
        const uint32_t code = in[i];
        TEST_ASSERT_TRUE(code > 0 && i + code <= n);
        for(uint32_t k = 1; k < code; k++) raw[len++] = in[i + k];
        i += code;
        if(i < n) raw[len++] = 0;
    }
    return len;
}

static void check_round_trip(uint32_t len)
{
    const uint32_t n = packet_encode(7, payload, len, out);
    TEST_ASSERT_EQUAL_UINT32(len + 5, n);
    TEST_ASSERT_NULL(memchr(out, 0, n - 1));
    TEST_ASSERT_EQUAL_HEX8(0, out[n - 1]);

    TEST_ASSERT_EQUAL_UINT32(len + 3, cobs_decode(out, n - 1));
    TEST_ASSERT_EQUAL_UINT8(7, raw[0]);
    if(len > 0) TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, raw + 1, len);
    TEST_ASSERT_EQUAL_HEX16(packet_crc16(raw, len + 1), (raw[len + 1] << 8) | raw[len + 2]);
}

void test_packet_crc16_check_value(void)
{
    TEST_ASSERT_EQUAL_HEX16(0x29B1, packet_crc16((const uint8_t *)"123456789", 9));
}

//Same bytes as in tests/test_serial_monitor.py
void test_packet_known_bytes(void)
{
    const uint8_t data[] = {0x11, 0x00, 0x22};
    const uint8_t expected[] = {0x03, 0x01, 0x11, 0x04, 0x22, 0x82, 0x07, 0x00};
    TEST_ASSERT_EQUAL_UINT32(sizeof(expected), packet_encode(1, data, sizeof(data), out));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, out, sizeof(expected));
}

void test_packet_round_trip(void)
{
    check_round_trip(0);
    memset(payload, 0, sizeof(payload));
    check_round_trip(1);
    check_round_trip(PACKET_MAX_PAYLOAD);
    memset(payload, 0xFF, sizeof(payload));
    check_round_trip(PACKET_MAX_PAYLOAD);
    for(uint32_t i = 0; i < sizeof(payload); i++) payload[i] = (uint8_t)(i % 5);
    check_round_trip(PACKET_MAX_PAYLOAD);
}

void test_packet_long_payload_is_cut(void)
{
    TEST_ASSERT_EQUAL_UINT32(PACKET_MAX_ENCODED, packet_encode(1, payload, sizeof(payload), out));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_packet_crc16_check_value);
    RUN_TEST(test_packet_known_bytes);
    RUN_TEST(test_packet_round_trip);
    RUN_TEST(test_packet_long_payload_is_cut);
    return UNITY_END();
}
