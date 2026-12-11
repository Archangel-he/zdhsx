import struct
VERSION = 3
LINE, RED, GREEN, CAMERA_OK = 1, 2, 4, 8
LINE_LEFT, LINE_RIGHT, LINE_SAMPLE = 16, 32, 64
NONE, STOP, YIELD, STRAIGHT, LEFT, RIGHT, HORN, UTURN, KEEP_LEFT, KEEP_RIGHT = range(10)

def crc16(data):
    crc = 0xffff
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xffff if crc & 0x8000 else (crc << 1) & 0xffff
    return crc

def encode(sequence, flags, error=0, heading=0, sign=0, score=0, cx=160, area=0):
    body = struct.pack('<4BHhhBBHH', 0xa5, 0x5a, VERSION, flags,
                       sequence & 65535, max(-1000, min(1000, int(error))),
                       max(-1000, min(1000, int(heading))), sign,
                       max(0, min(100, int(score))), max(0, min(319, int(cx))),
                       max(0, min(65535, int(area))))
    return body + struct.pack('<H', crc16(body))
