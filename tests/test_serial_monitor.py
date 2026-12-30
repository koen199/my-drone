import pytest

from tools.serial_monitor import LOG_FIELDS, LOG_STRUCT, PacketDecoder, cobs_decode, crc16

# Same bytes as in control_system/modules/tests/test_packet.c
PACKET = bytes([0x03, 0x01, 0x11, 0x04, 0x22, 0x82, 0x07, 0x00])
DECODED = (1, bytes([0x11, 0x00, 0x22]))


def test_crc16_check_value():
    assert crc16(b"123456789") == 0x29B1


def test_log_layout():
    assert LOG_STRUCT.size == 128
    assert len(LOG_STRUCT.unpack(bytes(128))) == len(LOG_FIELDS)


def test_known_packet():
    decoder = PacketDecoder()
    assert decoder.feed(PACKET + PACKET) == [DECODED, DECODED]
    assert decoder.errors == 0


def test_byte_by_byte():
    decoder = PacketDecoder()
    packets = [p for byte in PACKET for p in decoder.feed(bytes([byte]))]
    assert packets == [DECODED]


def test_partial_first_packet_is_not_an_error():
    decoder = PacketDecoder()
    assert decoder.feed(PACKET[3:] + PACKET) == [DECODED]
    assert decoder.errors == 0


@pytest.mark.parametrize("index", range(len(PACKET) - 1))
def test_corrupt_packet_is_rejected(index):
    corrupt = bytearray(PACKET)
    corrupt[index] ^= 0x40
    decoder = PacketDecoder()
    assert decoder.feed(PACKET + bytes(corrupt) + PACKET) == [DECODED, DECODED]
    assert decoder.errors == 1


def test_invalid_cobs():
    with pytest.raises(ValueError):
        cobs_decode(bytes([5, 1]))
