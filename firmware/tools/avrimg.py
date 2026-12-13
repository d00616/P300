#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""AVR firmware image for the XIAO (format: firmware/lib/avr_image.h).

    avrimg.py build/p300-avr.hex build/p300-avr.img

Converts the Intel HEX of avr-objcopy into contiguous segments (no gaps, no text encoding) and stores the CRC the
AVR reports in msg_info.fw_crc (CRC-16/CCITT-FALSE over all bytes in ascending address order).
"""
import struct
import sys


def crc16_ccitt(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def read_hex(path):
    base, mem = 0, {}
    for n, line in enumerate(open(path), 1):
        line = line.strip()
        if not line:
            continue
        if line[0] != ":":
            sys.exit(f"{path}:{n}: not Intel HEX")
        rec = bytes.fromhex(line[1:])
        if sum(rec) & 0xFF or len(rec) != rec[0] + 5:
            sys.exit(f"{path}:{n}: checksum or length wrong")
        count, addr, typ, data = rec[0], rec[1] << 8 | rec[2], rec[3], rec[4:4 + rec[0]]
        if typ == 0:
            for i, b in enumerate(data):
                a = base + addr + i
                if a in mem:
                    sys.exit(f"{path}:{n}: address 0x{a:x} twice")
                mem[a] = b
        elif typ == 1:
            break
        elif typ == 2:
            base = (data[0] << 8 | data[1]) << 4
        elif typ == 4:
            base = (data[0] << 8 | data[1]) << 16
    segs = []
    for a in sorted(mem):
        if segs and segs[-1][0] + len(segs[-1][1]) == a:
            segs[-1][1].append(mem[a])
        else:
            segs.append([a, bytearray([mem[a]])])
    return segs


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    segs = read_hex(sys.argv[1])
    data = b"".join(bytes(s[1]) for s in segs)
    crc = crc16_ccitt(data)
    out = b"P3AVRIMG" + struct.pack("<HHIHH", 1, len(segs), len(data), crc, 0)
    out += b"".join(struct.pack("<II", a, len(d)) for a, d in segs) + data
    open(sys.argv[2], "wb").write(out)
    print(f"{sys.argv[2]}: {len(segs)} segments, {len(data)} bytes, CRC 0x{crc:04x}")


if __name__ == "__main__":
    main()
