#!/usr/bin/env python3
"""Generates a tiny .nds with real ARM9/ARM7 code for integration-testing the core.
ARM9: r0 = 1+2+...+10 = 55, then spins.   ARM7: r0 = 0x42, r2 = 0x43, then spins.
Usage: make_test_rom.py out.nds"""
import struct, sys

def crc16(d):
    c = 0xFFFF
    for x in d:
        c ^= x
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return c

arm9 = [0xE3A00000, 0xE3A0100A, 0xE0800001, 0xE2511001, 0x1AFFFFFC, 0xEAFFFFFE]
arm7 = [0xE3A00042, 0xE3A01001, 0xE0802001, 0xEAFFFFFE]

rom = bytearray(0x1000)
rom[0:12] = b"CPUTEST".ljust(12, b"\0")
rom[12:16] = b"TEST"
rom[16:18] = b"01"
struct.pack_into("<IIII", rom, 0x20, 0x200, 0x02000000, 0x02000000, len(arm9) * 4)
struct.pack_into("<IIII", rom, 0x30, 0x400, 0x02380000, 0x02380000, len(arm7) * 4)
struct.pack_into("<I", rom, 0x80, len(rom))
for i, w in enumerate(arm9): struct.pack_into("<I", rom, 0x200 + 4 * i, w)
for i, w in enumerate(arm7): struct.pack_into("<I", rom, 0x400 + 4 * i, w)
struct.pack_into("<H", rom, 0x15E, crc16(rom[:0x15E]))
open(sys.argv[1] if len(sys.argv) > 1 else "cputest.nds", "wb").write(rom)
