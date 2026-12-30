"""Decode the serial packets of the STM32 firmware (serial.c, packet.c).

Usage: uv run python tools/serial_monitor.py COM5 [--csv log.csv]
"""

import argparse
import csv
import math
import struct
import time

BAUD_RATE = 921600
PRINT_PERIOD_S = 0.1

TYPE_LOG = 1
TYPE_TEXT = 2

# Must match LogRec in state_log.c
LOG_STRUCT = struct.Struct("<II30f")
LOG_FIELDS = [
    "seq", "time_us",
    "qw", "qx", "qy", "qz",
    "px", "py", "pz",
    "vx", "vy", "vz",
    "wx", "wy", "wz",
    "thrust_0", "thrust_1", "thrust_2", "thrust_3",
    "pressure",
    "imu_ax", "imu_ay", "imu_az",
    "imu_wx", "imu_wy", "imu_wz",
    "bias_ax", "bias_ay", "bias_az",
    "bias_wx", "bias_wy", "bias_wz",
]


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        if code == 0 or i + code > len(data):
            raise ValueError("invalid COBS data")
        out += data[i + 1 : i + code]
        i += code
        if code < 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


class PacketDecoder:
    """Turns received bytes, in chunks of any size, into (type, payload) packets."""

    def __init__(self):
        self.errors = 0
        self._buffer = bytearray()
        self._synced = False

    def feed(self, data: bytes) -> list[tuple[int, bytes]]:
        self._buffer += data
        *frames, rest = self._buffer.split(b"\0")
        self._buffer = bytearray(rest)

        packets = []
        for frame in frames:
            # The first frame is usually incomplete: not an error
            first = not self._synced
            self._synced = True
            if not frame:
                continue
            packet = self._decode(bytes(frame))
            if packet is not None:
                packets.append(packet)
            elif not first:
                self.errors += 1
        return packets

    @staticmethod
    def _decode(frame: bytes) -> tuple[int, bytes] | None:
        try:
            raw = cobs_decode(frame)
        except ValueError:
            return None
        if len(raw) < 3 or crc16(raw[:-2]) != int.from_bytes(raw[-2:], "big"):
            return None
        return raw[0], raw[1:-2]


def format_state(record: dict) -> str:
    w, x, y, z = (record[k] for k in ("qw", "qx", "qy", "qz"))
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    return f"roll: {math.degrees(roll):7.2f}  pitch: {math.degrees(pitch):7.2f}  z: {record['pz']:7.2f}"


def monitor(port, writer=None) -> None:
    decoder = PacketDecoder()
    errors = 0
    last_seq = None
    last_print = 0.0
    while True:
        for packet_type, payload in decoder.feed(port.read(port.in_waiting or 1)):
            if packet_type == TYPE_TEXT:
                print(payload.decode("ascii", "replace").replace("\r", ""), end="", flush=True)
            elif packet_type == TYPE_LOG and len(payload) == LOG_STRUCT.size:
                values = LOG_STRUCT.unpack(payload)
                record = dict(zip(LOG_FIELDS, values))
                seq = record["seq"]
                # A lower seq means the board was reset
                if last_seq is not None and seq > last_seq + 1:
                    print(f"[{seq - last_seq - 1} records lost]")
                last_seq = seq
                if writer:
                    writer.writerow(values)
                if time.monotonic() - last_print >= PRINT_PERIOD_S:
                    last_print = time.monotonic()
                    print(format_state(record))
            else:
                print(f"[unknown packet: type {packet_type}, {len(payload)} bytes]")
        if decoder.errors != errors:
            errors = decoder.errors
            print(f"[{errors} corrupt packets so far]")


def main() -> None:
    parser = argparse.ArgumentParser(description="Decode the serial output of the STM32 firmware")
    parser.add_argument("port", help="serial port, e.g. COM5")
    parser.add_argument("--csv", help="write every log record to this file")
    args = parser.parse_args()

    import serial

    try:
        with serial.Serial(args.port, BAUD_RATE, timeout=0.1) as port:
            if args.csv:
                with open(args.csv, "w", newline="") as f:
                    writer = csv.writer(f)
                    writer.writerow(LOG_FIELDS)
                    monitor(port, writer)
            else:
                monitor(port)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
