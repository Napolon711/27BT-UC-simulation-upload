"""Simulation-owned LibXR v1 codec and pinned 310-byte sentry_ref layout."""
import json
import struct
from pathlib import Path

FIELDS = json.loads(Path(__file__).with_name('wire_fields.json').read_text())
LAYOUT = struct.Struct('<' + ''.join(fmt for _, fmt in FIELDS))
assert LAYOUT.size == 310
COMMANDS = {'sentry_buy_bullet_num': 'H', 'sentry_remote_buy_bullet_times': 'H',
            'sentry_remote_buy_hp_times': 'H', 'sentry_state': 'B',
            'fold_cmd': 'B', 'chassis_mode': 'B'}


def crc8(data):
    value = 255
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0x8c if value & 1 else 0)
    return value


def topic_crc(name):
    value = 0xffffffff
    for byte in name.encode():
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0xedb88320 if value & 1 else 0)
    return value


def encode(name, payload, timestamp):
    head = (b'\x5a' + len(payload).to_bytes(3, 'little') +
            topic_crc(name).to_bytes(4, 'little') +
            (int(timestamp) % (1 << 48)).to_bytes(6, 'little') + b'\x01')
    head += bytes([crc8(head)])
    packet = head + payload
    return packet + bytes([crc8(packet)])


class Parser:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while self.buffer:
            if self.buffer[0] != 0x5a:
                del self.buffer[0]
                continue
            if len(self.buffer) < 16:
                break
            head = self.buffer[:16]
            size = int.from_bytes(head[1:4], 'little')
            if crc8(head[:15]) != head[15] or head[14] != 1 or size > 4096:
                del self.buffer[0]
                continue
            if len(self.buffer) < size + 17:
                break
            packet = bytes(self.buffer[:size + 17])
            if crc8(packet[:-1]) == packet[-1]:
                frames.append((int.from_bytes(head[4:8], 'little'), packet[16:-1]))
                del self.buffer[:size + 17]
            else:
                del self.buffer[0]
        return frames


def pack_summary(values):
    unknown = {'enemy_sentry_posture': 255}
    flattened = []
    for name, fmt in FIELDS:
        base = name.split('[')[0]
        default = (65535 if base in ('enemy_hp', 'enemy_bullet_17_remain') else
                   255 if base == 'enemy_major_status' else unknown.get(base, 0))
        count = int(fmt[:-1]) if fmt[:-1] else 1
        value = values.get(name, [default] * count if count > 1 else default)
        flattened.extend(value if count > 1 else [value])
    return LAYOUT.pack(*flattened)
