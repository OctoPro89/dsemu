// High-level emulation of the DS BIOS, direct boot, and optional real-BIOS installation.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "system.h"


// BIOS lookup tables used by the ARM7 sound driver (SWI 0x1A..0x1C). The pitch table follows 65536*(2^(i/768)-1) exactly,
// but the sine and volume tables are not reproducible from a simple formula, so the BIOS values are listed here.
// (Values cross-checked against the DeSmuME HLE BIOS tables; with a real BIOS dump via setBios() these are not used.)
static const int16_t kBiosSineTable[64] = {
    0, 804, 1608, 2410, 3212, 4011, 4808, 5602, 6393, 7179, 7962, 8739, 9512, 10278, 11039, 11793,
    12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530, 18204, 18868, 19519, 20159, 20787, 21403, 22005, 22594,
    23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790, 27245, 27683, 28105, 28510, 28898, 29268, 29621, 29956,
    30273, 30571, 30852, 31113, 31356, 31580, 31785, 31971, 32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757,
};
static const uint8_t kBiosVolumeTable[724] = {
    0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
    2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 3, 3, 3,
    3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3,
    3, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4,
    5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 6, 6, 6, 6, 6, 6, 6,
    6, 6, 6, 6, 6, 6, 6, 6, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 8, 8, 8, 8,
    8, 8, 8, 8, 8, 8, 8, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 10, 10, 10, 10, 10, 10, 10,
    10, 11, 11, 11, 11, 11, 11, 11, 11, 12, 12, 12, 12, 12, 12, 12, 12, 13, 13, 13, 13, 13, 13, 14,
    14, 14, 14, 14, 14, 14, 15, 15, 15, 15, 15, 16, 16, 16, 16, 16, 16, 17, 17, 17, 17, 17, 18, 18,
    18, 18, 18, 19, 19, 19, 19, 20, 20, 20, 20, 20, 21, 21, 21, 21, 22, 22, 22, 22, 23, 23, 23, 24,
    24, 24, 24, 25, 25, 25, 25, 26, 26, 26, 27, 27, 27, 28, 28, 28, 29, 29, 29, 30, 30, 30, 31, 31,
    31, 32, 32, 32, 33, 33, 34, 34, 34, 35, 35, 36, 36, 36, 37, 37, 38, 38, 39, 39, 39, 40, 40, 41,
    41, 42, 42, 43, 43, 44, 44, 45, 45, 46, 46, 47, 47, 48, 49, 49, 50, 50, 51, 51, 52, 53, 53, 54,
    54, 55, 56, 56, 57, 58, 58, 59, 60, 60, 61, 62, 63, 63, 64, 65, 66, 66, 67, 68, 69, 69, 70, 71,
    72, 73, 74, 74, 75, 76, 77, 78, 79, 80, 81, 82, 82, 83, 84, 85, 86, 87, 88, 89, 90, 91, 93, 94,
    95, 96, 97, 98, 99, 100, 101, 103, 104, 105, 106, 107, 109, 110, 111, 113, 114, 115, 117, 118, 119, 121, 122, 123,
    125, 126, 127, 32, 33, 33, 33, 34, 34, 35, 35, 35, 36, 36, 37, 37, 38, 38, 38, 39, 39, 40, 40, 41,
    41, 42, 42, 43, 43, 44, 44, 45, 45, 46, 46, 47, 47, 48, 48, 49, 49, 50, 51, 51, 52, 52, 53, 54,
    54, 55, 55, 56, 57, 57, 58, 59, 59, 60, 61, 62, 62, 63, 64, 64, 65, 66, 67, 67, 68, 69, 70, 71,
    71, 72, 73, 74, 75, 76, 77, 77, 78, 79, 80, 81, 82, 83, 84, 85, 86, 87, 88, 89, 90, 91, 92, 93,
    94, 95, 96, 98, 99, 100, 101, 102, 103, 105, 106, 107, 108, 109, 111, 112, 113, 115, 116, 117, 119, 120, 121, 123,
    124, 126, 126, 64, 65, 66, 67, 67, 68, 69, 70, 71, 71, 72, 73, 74, 75, 76, 76, 77, 78, 79, 80, 81,
    82, 83, 84, 85, 86, 87, 88, 89, 90, 91, 92, 93, 94, 95, 96, 97, 98, 100, 101, 102, 103, 104, 105, 107,
    108, 109, 110, 112, 113, 114, 116, 117, 118, 120, 121, 123, 124, 125, 126, 64, 65, 66, 66, 67, 68, 69, 70, 70,
    71, 72, 73, 74, 75, 75, 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 86, 87, 88, 89, 90, 91, 92, 93,
    94, 95, 96, 97, 98, 99, 101, 102, 103, 104, 105, 106, 108, 109, 110, 111, 113, 114, 115, 117, 118, 119, 121, 122,
    124, 125, 126, 127,
};

namespace dsemu {

// ===================================================================== BIOS images
// Layout of our built-in BIOS (both CPUs):
//   +0x00 reset/undef/abort/FIQ : B .
//   +0x08 SWI                   : trap id 1  -> NdsSystem::hleSwi
//   +0x18 IRQ                   : B +0x40, where a genuine-looking IRQ trampoline lives. It saves
//                                 r0-r3,r12,lr and jumps to the game's handler, whose address the
//                                 game stores at DTCM+0x3FFC (ARM9) / 0x0380FFFC (ARM7).
void NdsSystem::installHleBios() {
    realBios_ = false;
    std::fill(mem.bios9.begin(), mem.bios9.end(), 0);
    std::fill(mem.bios7.begin(), mem.bios7.end(), 0);
    auto put = [](std::vector<uint8_t>& b, uint32_t off, uint32_t w) { std::memcpy(&b[off], &w, 4); };
    const uint32_t h9[] = {0xE92D500F,   // STMFD sp!,{r0-r3,r12,lr}
                           0xEE190F11,   // MRC p15,0,r0,c9,c1,0    (DTCM region register)
                           0xE1A00620,   // MOV r0,r0,LSR #12
                           0xE1A00600,   // MOV r0,r0,LSL #12       -> DTCM base
                           0xE2800901,   // ADD r0,r0,#0x4000
                           0xE28FE000,   // ADD lr,pc,#0            (return address = LDMFD below)
                           0xE510F004,   // LDR pc,[r0,#-4]         -> user handler at DTCM+0x3FFC
                           0xE8BD500F,   // LDMFD sp!,{r0-r3,r12,lr}
                           0xE25EF004};  // SUBS pc,lr,#4
    const uint32_t h7[] = {0xE92D500F, 0xE3A00301 /*MOV r0,#0x04000000*/, 0xE28FE000,
                           0xE510F004 /*LDR pc,[r0,#-4] -> [0x03FFFFFC]*/, 0xE8BD500F, 0xE25EF004};
    for (auto* b : {&mem.bios9, &mem.bios7}) {
        for (uint32_t off : {0x00u, 0x04u, 0x0Cu, 0x10u, 0x14u, 0x1Cu}) put(*b, off, 0xEAFFFFFE);
        put(*b, 0x08, 0xE7F000F0 | (1u << 8));   // SWI -> HLE trap 1
        put(*b, 0x18, 0xEA000008);                // B 0x40
    }
    for (size_t i = 0; i < sizeof(h9) / 4; i++) put(mem.bios9, 0x40 + 4 * (uint32_t)i, h9[i]);
    for (size_t i = 0; i < sizeof(h7) / 4; i++) put(mem.bios7, 0x40 + 4 * (uint32_t)i, h7[i]);
}

bool NdsSystem::installRealBios(const std::vector<uint8_t>& a9, const std::vector<uint8_t>& a7) {
    if (a9.size() != 4096 || a7.size() != 16384) return false;
    mem.bios9 = a9;
    mem.bios7 = a7;
    realBios_ = true;
    return true;
}

// ===================================================================== direct boot
void NdsSystem::loadCartridge(std::vector<uint8_t> rom, const RomHeader& hdr) {
    rom_ = std::move(rom);
    hdr_ = hdr;

    // Backup (save) memory
    BackupChip::Kind kind = BackupChip::Kind::None; size_t size = 0; std::string why;
    if (overrideSet_) { kind = overrideKind_; size = overrideSize_; why = "explicit override"; }
    else if (!BackupChip::detect(rom_, hdr_, pendingSave_.size(), kind, size, why)) kind = BackupChip::Kind::None;
    backup_.configure(kind, size);
    backup_.log = [this](const std::string& m) { warn(m); };
    if (kind != BackupChip::Kind::None) {
        if (pendingSave_.size() == backup_.data().size()) backup_.load(pendingSave_);
        else if (!pendingSave_.empty())
            warn("existing save file is " + std::to_string(pendingSave_.size()) + " bytes but this game's chip is " +
                 std::to_string(backup_.data().size()) + " bytes: ignoring the file (delete it or fix the ROM entry)");
        warn("backup memory: " + backup_.describe() + " (" + why + ")");
    } else warn("backup memory: none detected");
    directBoot();
}

void NdsSystem::directBoot() {
    mem.wramcnt = 3;   // all shared WRAM to the ARM7 at boot; games reconfigure it early

    // Cartridge header copy and the handful of RAM words the BIOS/firmware leave behind.
    auto& ram = mem.mainRam;
    std::memcpy(&ram[0x3FFE00], rom_.data(), std::min<size_t>(0x170, rom_.size()));
    auto w32 = [&](uint32_t a, uint32_t v) { std::memcpy(&ram[a & 0x3FFFFF], &v, 4); };
    auto w16 = [&](uint32_t a, uint16_t v) { std::memcpy(&ram[a & 0x3FFFFF], &v, 2); };
    const uint32_t chipId = 0x00001FC2;
    w32(0x3FF800, chipId); w32(0x3FFC00, chipId);
    w32(0x3FF804, chipId); w32(0x3FFC04, chipId);
    w16(0x3FF850, 0x5835); w16(0x3FFC10, 0x5835);
    {   // header CRC16 (header +0x15E) and secure-area CRC16 (header +0x06C), as the BIOS leaves them
        uint16_t hcrc = 0, scrc = 0;
        if (rom_.size() >= 0x170) { std::memcpy(&hcrc, &rom_[0x15E], 2); std::memcpy(&scrc, &rom_[0x06C], 2); }
        w16(0x3FF808, hcrc); w16(0x3FF80A, scrc);
        w16(0x3FFC08, hcrc); w16(0x3FFC0A, scrc);
        w16(0x3FFC30, scrc);
    }
    w16(0x3FFC40, 0x0001);   // boot indicator: normal boot
    std::memcpy(&ram[0x3FFC80], spi_.userSettings(), 0x70);   // user settings, as copied by the real BIOS

    for (uint32_t i = 0; i < hdr_.arm9.size; i++) bus9.write8(hdr_.arm9.ramAddress + i, rom_[hdr_.arm9.romOffset + i]);
    for (uint32_t i = 0; i < hdr_.arm7.size; i++) bus7.write8(hdr_.arm7.ramAddress + i, rom_[hdr_.arm7.romOffset + i]);
    bus9.setupDirectBoot();

    mem.io9[0x300] = 1; mem.io7[0x300] = 1;   // POSTFLG: boot finished
    mem.io9[0x304] = 0x0F; mem.io9[0x305] = 0x82;   // POWCNT1: both LCDs + engines on, engine A on the top screen

    cpu9.reset(hdr_.arm9.entry);
    cpu9.setCpsr(0xD3); cpu9.r[13] = 0x00803FC0;   // SVC
    cpu9.setCpsr(0xD2); cpu9.r[13] = 0x00803FA0;   // IRQ
    cpu9.setCpsr(0xDF); cpu9.r[13] = 0x00803EC0;   // SYS

    cpu7.reset(hdr_.arm7.entry);
    cpu7.setCpsr(0xD3); cpu7.r[13] = 0x0380FFDC;
    cpu7.setCpsr(0xD2); cpu7.r[13] = 0x0380FFB0;
    cpu7.setCpsr(0xDF); cpu7.r[13] = 0x0380FF00;
}

// ===================================================================== HLE traps / SWI
bool NdsSystem::hle(int cpu, ArmCpu& c, uint32_t id) {
    if (id == 1) return hleSwi(cpu == 9 ? 0 : 1, c);
    warn("unknown HLE trap " + std::to_string(id));
    return false;
}

namespace {
uint32_t isqrt64(uint64_t x) {
    uint64_t res = 0, bit = 1ull << 62;
    while (bit > x) bit >>= 2;
    while (bit) { if (x >= res + bit) { x -= res + bit; res = (res >> 1) + bit; } else res >>= 1; bit >>= 2; }
    return (uint32_t)res;
}
}

bool NdsSystem::hleSwi(int c, ArmCpu& cpu) {
    IBus& b = c == 0 ? static_cast<IBus&>(bus9) : static_cast<IBus&>(bus7);
    uint32_t* r = cpu.r;
    uint32_t lr = r[14];
    bool thumb = cpu.spsrValue() & 0x20;
    uint32_t num = thumb ? (b.read8(lr - 2) & 0xFF) : ((b.read32((lr - 4) & ~3u) >> 16) & 0xFF);

    switch (num) {
    case 0x03: break;  // WaitByLoop: nothing to wait for

    case 0x04: case 0x05: {  // IntrWait / VBlankIntrWait
        uint32_t discard = num == 5 ? 1 : r[0], mask = num == 5 ? 1 : r[1];
        uint32_t flagsAddr = c == 0 ? bus9.dtcmBase() + 0x3FF8 : 0x0380FFF8;
        if (!intrWaiting_[c] && discard) b.write32(flagsAddr, b.read32(flagsAddr) & ~mask);
        uint32_t cur = b.read32(flagsAddr);
        if (cur & mask) {
            b.write32(flagsAddr, cur & ~mask);
            intrWaiting_[c] = false;
            break;
        }
        // Nothing yet: enable interrupts, halt, and re-run this trap after the IRQ handler returns.
        intrWaiting_[c] = true;
        irq_[c].ime = 1;
        updateIrq();
        cpu.setIrqDisabled(false);
        cpu.halted = true;
        return true;
    }

    case 0x06: case 0x07: cpu.halted = true; break;  // Halt / Sleep (wakes on IE & IF)

    case 0x09: {  // Div
        int32_t n = (int32_t)r[0], d = (int32_t)r[1];
        if (d == 0) { r[0] = n < 0 ? 0xFFFFFFFFu : 1; r[1] = (uint32_t)n; r[3] = 1; }
        else if (n == INT32_MIN && d == -1) { r[0] = 0x80000000u; r[1] = 0; r[3] = 0x80000000u; }
        else { int32_t q = n / d; r[0] = (uint32_t)q; r[1] = (uint32_t)(n % d); r[3] = (uint32_t)(q < 0 ? -q : q); }
        break;
    }

    case 0x08:   // SoundBias (ARM7): ramp SOUNDBIAS; the output level is not modelled, so just set the target
        if (c == 1) b.write16(0x04000088, r[0] ? 0x200 : 0);
        break;
    case 0x16: case 0x17: case 0x18: {   // Diff8bit (Wram / Vram) and Diff16bit unfilter
        uint32_t src = r[0], dst = r[1];
        uint32_t hdr = b.read32(src), size = hdr >> 8;
        src += 4;
        if (num == 0x18) {
            uint16_t acc = 0;
            for (uint32_t i = 0; i < size; i += 2, src += 2) { acc = (uint16_t)(acc + b.read16(src)); b.write16(dst + i, acc); }
        } else {
            uint8_t acc = 0; uint16_t pend = 0;
            for (uint32_t i = 0; i < size; i++) {
                acc = (uint8_t)(acc + b.read8(src++));
                if (num == 0x16) b.write8(dst + i, acc);
                else if (i & 1) { pend |= (uint16_t)(acc << 8); b.write16(dst + i - 1, pend); }
                else pend = acc;   // Vram variant: byte writes are not allowed, so pair them into halfwords
            }
            if (num == 0x17 && (size & 1)) b.write16(dst + size - 1, pend);
        }
        break;
    }
    case 0x0B: {  // CpuSet
        uint32_t src = r[0], dst = r[1], ctl = r[2], n = ctl & 0x1FFFFF;
        bool fill = ctl & (1u << 24), w32 = ctl & (1u << 26);
        if (w32) {
            src &= ~3u; dst &= ~3u;
            uint32_t v = b.read32(src);
            for (uint32_t i = 0; i < n; i++) { if (!fill) v = b.read32(src + 4 * i); b.write32(dst + 4 * i, v); }
        } else {
            src &= ~1u; dst &= ~1u;
            uint32_t v = b.read16(src);
            for (uint32_t i = 0; i < n; i++) { if (!fill) v = b.read16(src + 2 * i); b.write16(dst + 2 * i, v); }
        }
        break;
    }

    case 0x0C: {  // CpuFastSet (word count rounded up to a multiple of 8)
        uint32_t src = r[0] & ~3u, dst = r[1] & ~3u, ctl = r[2];
        uint32_t n = ((ctl & 0x1FFFFF) + 7) & ~7u;
        bool fill = ctl & (1u << 24);
        uint32_t v = b.read32(src);
        for (uint32_t i = 0; i < n; i++) { if (!fill) v = b.read32(src + 4 * i); b.write32(dst + 4 * i, v); }
        break;
    }

    case 0x0D: r[0] = isqrt64(r[0]); break;  // Sqrt

    case 0x0E: {  // GetCRC16
        uint32_t crc = r[0] & 0xFFFF, addr = r[1], len = r[2];
        for (uint32_t i = 0; i < len; i++) {
            crc ^= b.read8(addr + i) & 0xFF;
            for (int k = 0; k < 8; k++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
        }
        r[0] = crc;
        break;
    }

    case 0x0F: r[0] = 0; break;  // IsDebugger

    case 0x10: {  // BitUnPack
        uint32_t src = r[0], dst = r[1], info = r[2];
        uint32_t len = b.read16(info), srcW = b.read8(info + 2), dstW = b.read8(info + 3);
        uint32_t off = b.read32(info + 4);
        bool zeroFlag = off >> 31; off &= 0x7FFFFFFF;
        if (srcW == 0 || srcW > 8 || dstW == 0 || dstW > 32) break;
        uint64_t out = 0; uint32_t outBits = 0;
        for (uint32_t i = 0; i < len; i++) {
            uint32_t byte = b.read8(src + i);
            for (uint32_t bit = 0; bit < 8; bit += srcW) {
                uint32_t v = (byte >> bit) & ((1u << srcW) - 1);
                if (v || zeroFlag) v += off;
                out |= (uint64_t)(v & (dstW == 32 ? 0xFFFFFFFFu : ((1u << dstW) - 1))) << outBits;
                outBits += dstW;
                if (outBits >= 32) { b.write32(dst, (uint32_t)out); dst += 4; out >>= 32; outBits -= 32; }
            }
        }
        break;
    }

    case 0x11: case 0x12: {  // LZ77 decompress (to byte / halfword writes)
        uint32_t src = r[0], dst = r[1];
        uint32_t hdr = b.read32(src), size = hdr >> 8;
        src += 4;
        std::vector<uint8_t> out; out.reserve(size);
        while (out.size() < size) {
            uint32_t flags = b.read8(src++);
            for (int i = 0; i < 8 && out.size() < size; i++, flags <<= 1) {
                if (flags & 0x80) {
                    uint32_t b0 = b.read8(src++), b1 = b.read8(src++);
                    uint32_t len = (b0 >> 4) + 3, disp = (((b0 & 0xF) << 8) | b1) + 1;
                    for (uint32_t k = 0; k < len && out.size() < size; k++)
                        out.push_back(out.size() >= disp ? out[out.size() - disp] : 0);
                } else out.push_back((uint8_t)b.read8(src++));
            }
        }
        if (num == 0x11) for (size_t i = 0; i < out.size(); i++) b.write8(dst + (uint32_t)i, out[i]);
        else for (size_t i = 0; i < out.size(); i += 2)
            b.write16(dst + (uint32_t)i, out[i] | ((i + 1 < out.size() ? out[i + 1] : 0) << 8));
        break;
    }

    // Sound tables. The real BIOS has them in ROM; these are computed from their defining formulas.
    case 0x1A: r[0] = r[0] < 64 ? (uint32_t)(int32_t)kBiosSineTable[r[0]] : 0; break;                                            // GetSineTable (64 entries)
    case 0x1B: r[0] = r[0] < 768 ? (uint32_t)std::lround(65536.0 * (std::pow(2.0, r[0] / 768.0) - 1.0)) : 0; break;          // GetPitchTable (768 entries)
    case 0x1C: r[0] = r[0] < 724 ? kBiosVolumeTable[r[0]] : 0; break;                                                              // GetVolumeTable (724 entries)

    case 0x13: {  // Huffman decompress
        uint32_t src = r[0], dst = r[1];
        uint32_t hdr = b.read32(src), size = hdr >> 8, bits = hdr & 0xF;
        if (bits != 4 && bits != 8) break;
        uint32_t treeBytes = ((uint32_t)b.read8(src + 4) + 1) * 2, root = src + 5, stream = src + 4 + treeBytes;
        std::vector<uint8_t> out; out.reserve(size);
        uint32_t node = root, word = 0, wordBits = 0, pendingNibble = 0; bool haveNibble = false;
        while (out.size() < size) {
            if (wordBits == 0) { word = b.read32(stream); stream += 4; wordBits = 32; }
            uint32_t bit = (word >> 31) & 1; word <<= 1; wordBits--;
            uint32_t nodeByte = b.read8(node);
            uint32_t next = (node & ~1u) + (nodeByte & 0x3F) * 2 + 2 + bit;
            bool leaf = bit ? (nodeByte & 0x40) : (nodeByte & 0x80);
            if (leaf) {
                uint32_t v = b.read8(next);
                if (bits == 8) out.push_back((uint8_t)v);
                else if (!haveNibble) { pendingNibble = v & 0xF; haveNibble = true; }
                else { out.push_back((uint8_t)(pendingNibble | ((v & 0xF) << 4))); haveNibble = false; }
                node = root;
            } else node = next;
        }
        for (size_t i = 0; i + 3 < out.size() + 3; i += 4) {
            uint32_t w = 0; for (int k = 0; k < 4 && i + k < out.size(); k++) w |= (uint32_t)out[i + k] << (8 * k);
            b.write32(dst + (uint32_t)i, w);
        }
        break;
    }

    case 0x14: case 0x15: {  // Run-length decompress
        uint32_t src = r[0], dst = r[1];
        uint32_t hdr = b.read32(src), size = hdr >> 8;
        src += 4;
        std::vector<uint8_t> out; out.reserve(size);
        while (out.size() < size) {
            uint32_t f = b.read8(src++);
            if (f & 0x80) { uint32_t len = (f & 0x7F) + 3, v = b.read8(src++); for (uint32_t k = 0; k < len && out.size() < size; k++) out.push_back((uint8_t)v); }
            else { uint32_t len = (f & 0x7F) + 1; for (uint32_t k = 0; k < len && out.size() < size; k++) out.push_back((uint8_t)b.read8(src++)); }
        }
        if (num == 0x14) for (size_t i = 0; i < out.size(); i++) b.write8(dst + (uint32_t)i, out[i]);
        else for (size_t i = 0; i < out.size(); i += 2)
            b.write16(dst + (uint32_t)i, out[i] | ((i + 1 < out.size() ? out[i + 1] : 0) << 8));
        break;
    }

    default: {
        char buf[96];
        std::snprintf(buf, sizeof buf, "ARM%d: unhandled SWI 0x%02X (HLE BIOS)", c == 0 ? 9 : 7, num);
        warn(buf);
        break;
    }
    }

    cpu.returnFromException(cpu.r[14]);
    return false;
}

} // namespace dsemu
