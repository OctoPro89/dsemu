# dsemu — Nintendo DS emulator (C++ 17)

## Build
    cmake -B build && cmake --build build --config Release
    ctest --test-dir build -C Release        # runs dsemu_tests
## BIOS
By default the emulator uses a built-in HLE BIOS so no real BIOS is needed. To use real dumps however, provide:
- `--bios9 biosnds9.bin --bios7 biosnds7.bin` (Win32 and headless on the command line), or
- drop `bios9.bin` + `bios7.bin` (or `biosnds9.bin` + `biosnds7.bin`) next to the exe or the ROM (Win32 auto-detects).
Sizes must be exactly 4096 (ARM9) and 16384 (ARM7) bytes; otherwise fallback HLE is used.
Games direct-boot (firmware/boot ROM sequence is not emulated); the real BIOS supplies the exception
vectors, IRQ handler and SWI code. API: `Emulator::setBios()` before `loadRom()`.

HLE SWIs implemented: WaitByLoop, IntrWait, VBlankIntrWait, Halt, Sleep, Div, CpuSet, CpuFastSet, Sqrt,
GetCRC16, IsDebugger, BitUnPack, LZ77 (8/16-bit), RLE (8/16-bit). Unhandled ones are reported through
`Emulator::setLogHandler()`. Not yet: Huffman, SoftReset, sound tables.

## Saves
Win32 keeps `<rom name>.sav` next to the ROM: loaded at start, written (atomically) shortly after the game saves
and on exit to prevent save loss. The chip type comes from, in order: the size of an existing .sav, a small built-in table (Pokemon gen 4/5
= 512 KB Flash), then Nintendo-SDK version strings found in the ROM (FLASH_V/FLASH512_V/FLASH1M_V/FRAM_V/EEPROM_V).
EEPROM size cannot be told apart from strings, so a new EEPROM game defaults to 64 KB; override with
`--savetype eeprom|flash|fram|none --savesize BYTES` (Win32 and headless). The title bar shows what was chosen.

## Audio
`Emulator::readAudio()` returns the stereo int16 frames produced so far (`Emulator::audioSampleRate()` = 32728.5 Hz).
Win32 plays them through waveOut. Headless can dump them: `--wav out.wav`.

## When a game doesn't work (white/black screen, hang)
The Windows app writes two files next to the exe: `dsemu.log` (one-time warnings: unhandled BIOS calls, undefined
instructions, unmapped memory accesses, unknown cartridge commands, save-chip choice) and `dsemu_diag.txt`, a state
report written when you press **F1** and automatically 8 and 30 seconds after start. It lists each CPU's registers, the
addresses it spends its time at (a stuck loop shows up as ~100% on a few addresses) with the code around them, the last 48
hardware-register accesses, interrupt counts and timer state, display/3D/VRAM state, all warnings, and a short
instruction-level trace of each CPU (with the memory it reads and writes) that shows exactly what a stuck loop is polling. Headless: `--diag`.
Emulator needs to be compiled with "DSEMU_DIAG" defined in preprocessor.

## Status
| Milestone | State |
|-----------|-------|
| M1 scaffold, ROM header, frontends                      | done |
| M2 CPUs, memory map, direct boot                        | done |
| M3 scheduler, IRQs, timers, DMA, IPC, cart, HLE BIOS   | done (178 checks, ASan/UBSan clean) |
| M4 2D engines, VRAM banks, video output                 | done (text/affine/extended/bitmap BGs, sprites, windows, blending) |
| M5 audio, touchscreen, RTC, firmware settings, saves   | done (458 checks, ASan/UBSan clean) |
| M6 3D engine                                            | done (508 checks, ASan/UBSan clean) |
| M7 polish: speed, accuracy, remaining gaps              | next |

Not yet: sound capture units, keypad interrupt, Wi-Fi, firmware writes, GBA slot.

3D engine: command FIFO (packed + direct registers + geometry-FIFO DMA), 4 matrix stacks, vertex transform, lighting
(diffuse/ambient/specular/emission, shininess table), clipping against all six planes, triangles/quads/strips,
back-face culling, z- and w-buffering, perspective-correct textures in every format (A3I5, 4/16/256-color, 4x4
compressed, A5I3, direct), modulation/decal/toon/highlight, alpha blending with translucent sorting, alpha test,
fog, edge marking, clear color/depth, viewport, BOX/POS/VEC test. Commands execute instantly and the scene renders at
the VBlank after SWAP_BUFFERS (displayed from the next frame, as on hardware). Floating point inside the rasterizer
means output is close to, not bit-identical with, the hardware. Not implemented: shadow-polygon stencil, anti-aliasing,
rear-plane bitmap mode, texture-coordinate transform modes 2-3.

2D limitations so far: no main-memory display mode (capture source B from main memory is also missing), no 3D layer on BG0 (comes with M6),
no OBJ mosaic, bitmap-OBJ alpha is treated as opaque.
