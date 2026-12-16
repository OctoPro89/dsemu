// Peripheral tests: backup chips, SPI (firmware/touch/power), RTC, sound unit, save detection.
#include "rtc.h"
#include <algorithm>
#include <cstring>
#include <vector>
#include "check.h"
#include "dsemu/emulator.h"
#include "system.h"

using namespace dsemu;

namespace {

constexpr uint32_t IO = 0x04000000;

void park(NdsSystem& s) { s.cpu9.halted = s.cpu7.halted = true; }

std::vector<uint8_t> xferAll(BackupChip& c, std::initializer_list<uint8_t> bytes, int reads = 0) {
    std::vector<uint8_t> out;
    size_t n = bytes.size() + reads, i = 0;
    for (uint8_t b : bytes) { i++; c.xfer(b, i < n); }
    for (int r = 0; r < reads; r++) { i++; out.push_back(c.xfer(0, i < n)); }
    return out;
}

void testBackupChips() {
    // The chip model mirrors DeSmuME's BackupDevice: one byte-wise state machine, plain overwrite writes,
    // WEL set by 0x06 and only cleared by 0x04, erase / ID commands unhandled, never busy.
    {   // 64 KB EEPROM (2 address bytes)
        BackupChip c; c.configure(BackupChip::Kind::Eeprom, 65536);
        xferAll(c, {0x02, 0x01, 0x23, 0xDE, 0xAD});                // write without WEL: ignored
        CHECK_EQ(xferAll(c, {0x03, 0x01, 0x23}, 2)[0], 0xFF);
        xferAll(c, {0x06});
        xferAll(c, {0x02, 0x01, 0x23, 0xDE, 0xAD, 0xBE, 0xEF});
        auto r = xferAll(c, {0x03, 0x01, 0x23}, 4);
        CHECK_EQ(r[0], 0xDE); CHECK_EQ(r[3], 0xEF);
        CHECK_EQ(xferAll(c, {0x05}, 1)[0] & 2, 2);                 // WEL stays set after a write (DeSmuME)
        xferAll(c, {0x04});
        CHECK_EQ(xferAll(c, {0x05}, 1)[0] & 2, 0);
    }
    {   // 512 B EEPROM: 1 address byte, A8 in the command
        BackupChip c; c.configure(BackupChip::Kind::Eeprom, 512);
        xferAll(c, {0x06});
        xferAll(c, {0x0A, 0x10, 0x5A});                            // 0x0A: A8 set -> address 0x110
        CHECK_EQ(xferAll(c, {0x0B, 0x10}, 1)[0], 0x5A);
        CHECK_EQ(xferAll(c, {0x03, 0x10}, 1)[0], 0xFF);
    }
    {   // Flash 512 KB: 3 address bytes, writes overwrite, erase/ID are not implemented (ignored)
        BackupChip c; c.configure(BackupChip::Kind::Flash, 512 * 1024);
        xferAll(c, {0x06});
        xferAll(c, {0x02, 0x01, 0x00, 0x00, 0xAA});
        CHECK_EQ(xferAll(c, {0x03, 0x01, 0x00, 0x00}, 1)[0], 0xAA);
        xferAll(c, {0x0A, 0x01, 0x00, 0x00, 0x77});                // 0x0A behaves as 0x02: overwrite, no page erase
        xferAll(c, {0x0A, 0x01, 0x00, 0x01, 0x78, 0x79});
        auto r = xferAll(c, {0x03, 0x01, 0x00, 0x00}, 3);
        CHECK_EQ(r[0], 0x77); CHECK_EQ(r[1], 0x78); CHECK_EQ(r[2], 0x79);
        xferAll(c, {0xD8, 0x01, 0x00, 0x00});                      // sector erase: ignored
        CHECK_EQ(xferAll(c, {0x03, 0x01, 0x00, 0x00}, 1)[0], 0x77);
        std::vector<uint8_t> big = {0x0A, 0x00, 0x00, 0x00};       // a write longer than a page runs straight on
        for (int i = 0; i < 300; i++) big.push_back((uint8_t)i);
        { for (size_t i = 0; i < big.size(); i++) c.xfer(big[i], i + 1 < big.size()); }
        CHECK_EQ(xferAll(c, {0x03, 0x00, 0x01, 0x2B}, 1)[0], 0x2B);   // byte 299 = (299 & 0xFF) = 0x2B
        CHECK_EQ(xferAll(c, {0x05}, 1)[0] & 1, 0);                 // never busy
    }
    {   // detection priority and rules
        std::vector<uint8_t> rom(0x4000, 0); RomHeader h; h.gameCode = "ABCD";
        BackupChip::Kind k; size_t sz; std::string why;
        CHECK(!BackupChip::detect(rom, h, 0, k, sz, why));
        CHECK(BackupChip::detect(rom, h, 65536, k, sz, why));
        CHECK(k == BackupChip::Kind::Eeprom && sz == 65536);
        CHECK(BackupChip::detect(rom, h, 524288, k, sz, why));
        CHECK(k == BackupChip::Kind::Flash && sz == 524288);
        h.gameCode = "IREO";                                        // Pokemon Black 2
        CHECK(BackupChip::detect(rom, h, 0, k, sz, why));
        CHECK(k == BackupChip::Kind::Flash && sz == 512 * 1024);
        h.gameCode = "ABCD";
        const char* tag = "FLASH1M_V102";
        std::memcpy(&rom[0x100], tag, std::strlen(tag));
        CHECK(BackupChip::detect(rom, h, 0, k, sz, why));
        CHECK(k == BackupChip::Kind::Flash && sz == 1024 * 1024);
    }
}

// ARM-side AUXSPI port: AUXSPICNT at 0x1A0, AUXSPIDATA at 0x1A2
uint8_t auxXfer(NdsSystem& s, uint8_t b, bool hold) {
    s.bus9.write16(IO + 0x1A0, 0xA000 | (hold ? 0x40 : 0));
    s.bus9.write8(IO + 0x1A2, b);
    return (uint8_t)s.bus9.read8(IO + 0x1A2);
}

void testAuxSpiBackup() {
    NdsSystem s; park(s);
    s.backup().configure(BackupChip::Kind::Flash, 256 * 1024);
    auxXfer(s, 0x06, false);
    auxXfer(s, 0x02, true); auxXfer(s, 0x00, true); auxXfer(s, 0x01, true); auxXfer(s, 0x02, true); auxXfer(s, 0x5A, false);
    auxXfer(s, 0x03, true); auxXfer(s, 0x00, true); auxXfer(s, 0x01, true); auxXfer(s, 0x02, true);
    CHECK_EQ(auxXfer(s, 0, false), 0x5A);
    CHECK(s.backup().dirty());
    CHECK_EQ(s.backup().data()[0x102], 0x5A);
    // serial mode disabled: transfers don't reach the chip
    s.bus9.write16(IO + 0x1A0, 0x8000);
    s.bus9.write8(IO + 0x1A2, 0x06);
}

// ARM7 SPI port: SPICNT 0x1C0, SPIDATA 0x1C2
uint32_t spiXfer(NdsSystem& s, int dev, uint32_t byte, bool hold, bool wide = false) {
    s.bus7.write16(IO + 0x1C0, 0x8000 | (dev << 8) | (hold ? 0x800 : 0) | (wide ? 0x400 : 0));
    s.bus7.write16(IO + 0x1C2, byte);
    return s.bus7.read16(IO + 0x1C2);
}

void testSpi() {
    NdsSystem s; park(s);
    // firmware: JEDEC id, header, user-settings touch calibration
    CHECK_EQ(spiXfer(s, 1, 0x9F, true), 0);
    CHECK_EQ(spiXfer(s, 1, 0, true), 0x20); CHECK_EQ(spiXfer(s, 1, 0, true), 0x40); CHECK_EQ(spiXfer(s, 1, 0, false), 0x12);
    spiXfer(s, 1, 0x03, true); spiXfer(s, 1, 0x00, true); spiXfer(s, 1, 0x00, true); spiXfer(s, 1, 0x20, true);
    CHECK_EQ(spiXfer(s, 1, 0, true), 0xC0); CHECK_EQ(spiXfer(s, 1, 0, false), 0x7F);   // user settings offset 0x7FC0
    spiXfer(s, 1, 0x03, true); spiXfer(s, 1, 0x03, true); spiXfer(s, 1, 0xFE, true); spiXfer(s, 1, 0x58, true);
    CHECK_EQ(spiXfer(s, 1, 0, true), 0x00); CHECK_EQ(spiXfer(s, 1, 0, false), 0x01);   // ADC x1 = 0x0100

    // touchscreen
    s.setKeys(0, true, 100, 50);
    auto touchRead = [&](uint8_t cmd) {
        spiXfer(s, 2, cmd, true);
        uint32_t hi = spiXfer(s, 2, 0, true), lo = spiXfer(s, 2, 0, false);
        return ((hi & 0x7F) << 5) | (lo >> 3);
    };
    CHECK_EQ(touchRead(0xD0), 100 * 16);       // X
    CHECK_EQ(touchRead(0x90), 50 * 16);        // Y
    CHECK((s.bus7.read16(IO + 0x136) & 0x40) == 0);   // pen-down bit is active low
    s.setKeys(0, false, 0, 0);
    CHECK_EQ(touchRead(0xD0), 0);
    CHECK((s.bus7.read16(IO + 0x136) & 0x40) != 0);

    // 16-bit transfer mode: command in the high byte, result in the following transfer
    s.setKeys(0, true, 200, 10);
    uint32_t r1 = spiXfer(s, 2, 0xD000, true, true);        // [command, 0] -> [0, high 7 bits]
    uint32_t r2 = spiXfer(s, 2, 0x0000, false, true);       // next transfer starts with the low 5 bits
    CHECK_EQ(((r1 & 0x7F) << 5) | ((r2 >> 8) >> 3), 200 * 16);

    // power management registers
    spiXfer(s, 0, 0x84, true); CHECK_EQ(spiXfer(s, 0, 0, false), 0x4F);   // read register 4
    spiXfer(s, 0, 0x00, true); spiXfer(s, 0, 0x0D, false);
    spiXfer(s, 0, 0x80, true); CHECK_EQ(spiXfer(s, 0, 0, false), 0x0D);

    // SPI IRQ
    s.bus7.write32(IO + 0x210, 1u << 23);
    s.bus7.write16(IO + 0x1C0, 0x8000 | 0x4000 | (2 << 8));
    s.bus7.write16(IO + 0x1C2, 0);
    CHECK_EQ(s.bus7.read32(IO + 0x214) & (1u << 23), 1u << 23);
}

void testUserSettingsAtBoot() {
    std::vector<uint8_t> rom(0x1000, 0);
    uint32_t a[] = {0x200, 0x02000000, 0x02000000, 0x10, 0x400, 0x02380000, 0x02380000, 0x10};
    std::memcpy(&rom[0x20], &a[0], 16); std::memcpy(&rom[0x30], &a[4], 16);
    RomHeader h; CHECK(parseRomHeader(rom, h) == RomError::None);
    NdsSystem s; s.loadCartridge(rom, h); park(s);
    CHECK_EQ(s.bus9.read16(0x027FFCD8), 0x0100);              // touch calibration ADC x1
    CHECK_EQ(s.bus9.read8(0x027FFC86), 'P');                  // nickname starts at +6
    CHECK_EQ(s.bus9.read8(0x027FFCDC), 16);                   // pixel x1
}

// --- RTC bit-banging, libnds style
struct RtcPort {
    NdsSystem& s; bool msb;
    void w(uint16_t v) { s.bus7.write16(IO + 0x138, v); }
    uint8_t rev(uint8_t b) { uint8_t r = 0; for (int i = 0; i < 8; i++) if (b & (1 << i)) r |= 1 << (7 - i); return r; }
    // Only the COMMAND byte has two bit-order forms; data is always LSB-first (desmume rtc.cpp, hardware behaviour)
    void sendByte(uint8_t b, bool command = false) {
        for (int i = 0; i < 8; i++) {
            int bit = (msb && command) ? (b >> (7 - i)) & 1 : (b >> i) & 1;
            w(0x4 | 0x10 | bit);          // CS, output, SCK low
            w(0x4 | 0x10 | 0x2 | bit);    // SCK high: chip samples
        }
    }
    uint8_t readByte() {
        uint8_t v = 0;
        for (int i = 0; i < 8; i++) {
            w(0x4);                       // SCK low (input): chip presents the bit
            w(0x4 | 0x2);                 // SCK high
            int bit = s.bus7.read16(IO + 0x138) & 1;
            v |= bit << i;
        }
        return v;
    }
    void begin() { w(0x2); w(0x4 | 0x2 | 0x10); }
    void end() { w(0x2); }
    std::vector<uint8_t> read(int reg, int n) {
        begin(); uint8_t cmd = (uint8_t)(0x60 | (reg << 1) | 1); sendByte(cmd, true);
        std::vector<uint8_t> out; for (int i = 0; i < n; i++) out.push_back(readByte());
        end(); return out;
    }
    void write(int reg, std::vector<uint8_t> data) {
        begin(); uint8_t cmd = (uint8_t)(0x60 | (reg << 1)); sendByte(cmd, true);
        for (uint8_t b : data) sendByte(b);
        end();
    }
};

void testRtc() {
    for (int msb = 0; msb < 2; msb++) {
        NdsSystem s; park(s);
        s.setRtcLocalTime(2023, 5, 17, 13, 45, 30);
        RtcPort p{s, msb != 0};
        auto dt = p.read(2, 7);
        CHECK_EQ(dt[0], 0x23); CHECK_EQ(dt[1], 0x05); CHECK_EQ(dt[2], 0x17); CHECK_EQ(dt[3], 3);   // Wednesday
        CHECK_EQ(dt[4], 0x13); CHECK_EQ(dt[5], 0x45); CHECK_EQ(dt[6], 0x30);
        auto t = p.read(3, 3);
        CHECK_EQ(t[0], 0x13); CHECK_EQ(t[2], 0x30);
        CHECK_EQ(p.read(0, 1)[0], 0x02);                          // status 1: 24-hour mode

        // set the clock and read it back
        p.write(2, {0x31, 0x12, 0x31, 0x00, 0x23, 0x59, 0x58});   // 2031-12-31 23:59:58
        auto dt2 = p.read(2, 7);
        CHECK_EQ(dt2[0], 0x31); CHECK_EQ(dt2[1], 0x12); CHECK_EQ(dt2[2], 0x31);
        CHECK_EQ(dt2[3], 3);                                      // Wednesday
        CHECK_EQ(dt2[4], 0x23); CHECK_EQ(dt2[5], 0x59);
        // time keeps running with emulated time: 3 seconds later it is the next year
        s.runCycles((uint64_t)(3.0 * 67027964.0));
        auto dt3 = p.read(2, 7);
        CHECK_EQ(dt3[0], 0x32); CHECK_EQ(dt3[1], 0x01); CHECK_EQ(dt3[2], 0x01);
        CHECK_EQ(dt3[4], 0x00); CHECK_EQ(dt3[6], 0x01);

        // 12-hour mode reports the PM flag
        p.write(0, {0x00});
        p.write(2, {0x24, 0x02, 0x29, 0x04, 0x15, 0x10, 0x00});   // 2024-02-29 (leap day) 3 PM
        auto dt4 = p.read(2, 7);
        CHECK_EQ(dt4[2], 0x29); CHECK_EQ(dt4[4], 0x03 | 0x40);
    }
}

// --- sound
struct Snd {
    NdsSystem s;
    Snd() { park(s); s.bus7.write16(IO + 0x500, 0x8000 | 127); }   // master enable, volume 127
    void channel(int ch, uint32_t cnt, uint32_t sad, uint32_t tmr, uint32_t pnt, uint32_t len) {
        uint32_t b = IO + 0x400 + ch * 16;
        s.bus7.write32(b + 4, sad); s.bus7.write16(b + 8, tmr); s.bus7.write16(b + 10, pnt); s.bus7.write32(b + 12, len);
        s.bus7.write32(b, cnt | 0x80000000u);
    }
    std::vector<int16_t> run(int samples) {
        s.runCycles(2048ull * samples);
        std::vector<int16_t> out(samples * 2 + 64);
        size_t n = s.readAudio(out.data(), samples);
        out.resize(n * 2);
        return out;
    }
};

int32_t expectOut(int sample16, int vol, int pan, int div, int master, bool left) {
    static const int sh[4] = {0, 1, 2, 4};
    int32_t v = (sample16 * vol) >> 7; v >>= sh[div];
    int32_t ch = left ? (v * (128 - pan)) >> 7 : (v * pan) >> 7;
    return (ch * master) >> 7;
}

void testSound() {
    // PCM8, looping, one output sample per timer step (period 512 ticks)
    {
        Snd t;
        const uint8_t pcm[4] = {0x40, 0xC0, 0x20, 0x80};
        for (int i = 0; i < 4; i++) t.s.bus7.write8(0x02000000 + i, pcm[i]);
        t.channel(0, 127 | (64 << 16) | (1 << 27), 0x02000000, 0x10000 - 512, 0, 1);
        CHECK(t.s.bus7.read32(IO + 0x400) & 0x80000000u);
        auto o = t.run(8);
        CHECK(o.size() >= 16);
        for (int i = 0; i < 8; i++) {
            int s8 = (int8_t)pcm[i % 4] * 256;
            CHECK_EQ(o[2 * i], expectOut(s8, 127, 64, 0, 127, true));
            CHECK_EQ(o[2 * i + 1], expectOut(s8, 127, 64, 0, 127, false));
        }
    }
    // pan, volume divider, master volume, enable
    {
        Snd t;
        for (int i = 0; i < 4; i++) t.s.bus7.write8(0x02000000 + i, 0x40);
        t.channel(0, 100 | (1 << 8) | (0 << 16) | (1 << 27), 0x02000000, 0x10000 - 512, 0, 1);   // /2, hard left
        auto o = t.run(2);
        CHECK_EQ(o[0], expectOut(0x4000, 100, 0, 1, 127, true));
        CHECK_EQ(o[1], 0);
        t.s.bus7.write16(IO + 0x500, 0x8000 | 64);                 // master volume 64
        auto o2 = t.run(2);
        CHECK_EQ(o2[0], expectOut(0x4000, 100, 0, 1, 64, true));
        t.s.bus7.write16(IO + 0x500, 127);                         // master disable
        auto o3 = t.run(2);
        CHECK_EQ(o3[0], 0); CHECK_EQ(o3[1], 0);
    }
    // one-shot finishes, clears busy, and can be retriggered
    {
        Snd t;
        for (int i = 0; i < 8; i++) t.s.bus7.write8(0x02000000 + i, 0x40);
        t.channel(2, 127 | (64 << 16) | (2 << 27), 0x02000000, 0x10000 - 512, 0, 2);   // 8 samples, one-shot
        t.run(4);
        CHECK(t.s.bus7.read32(IO + 0x420) & 0x80000000u);
        t.run(8);
        CHECK(!(t.s.bus7.read32(IO + 0x420) & 0x80000000u));
        auto silent = t.run(2);
        CHECK_EQ(silent[0], 0);
        t.channel(2, 127 | (64 << 16) | (2 << 27), 0x02000000, 0x10000 - 512, 0, 2);   // retrigger
        auto again = t.run(2);
        CHECK(again[0] != 0);
    }
    // IMA-ADPCM against an independent decoder
    {
        Snd t;
        static const int steps[89] = {7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,66,73,80,88,97,107,118,130,143,157,173,190,209,230,253,279,307,337,371,408,449,494,544,598,658,724,796,876,963,1060,1166,1282,1411,1552,1707,1878,2066,2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,5894,6484,7132,7845,8630,9493,10442,11487,12635,13899,15289,16818,18500,20350,22385,24623,27086,29794,32767};
        static const int itab[8] = {-1,-1,-1,-1,2,4,6,8};
        uint32_t hdr = 0x2000 | (10u << 16);                       // pcm = 0x2000, index = 10
        t.s.bus7.write32(0x02000000, hdr);
        const uint8_t nib[16] = {7,3,12,5,0,9,15,1,6,2,14,4,8,10,11,13};
        for (int i = 0; i < 8; i++) t.s.bus7.write8(0x02000004 + i, (uint8_t)(nib[2 * i] | (nib[2 * i + 1] << 4)));
        t.channel(1, 127 | (64 << 16) | (1 << 27) | (2u << 29), 0x02000000, 0x10000 - 512, 1, 2);   // loop from word 1, 2 data words
        auto o = t.run(16);
        int pcm = 0x2000, idx = 10;
        for (int i = 0; i < 16; i++) {
            int n = nib[i], st = steps[idx], diff = st >> 3;
            if (n & 1) diff += st >> 2;
            if (n & 2) diff += st >> 1;
            if (n & 4) diff += st;
            pcm = (n & 8) ? std::max(-0x7FFF, pcm - diff) : std::min(0x7FFF, pcm + diff);
            idx = std::max(0, std::min(88, idx + itab[n & 7]));
            CHECK_EQ(o[2 * i], expectOut(pcm, 127, 64, 0, 127, true));
        }
        // the loop restores the decoder state captured at the loop point, so the next pass repeats exactly
        auto o2 = t.run(16);
        bool same = true; for (int i = 0; i < 32; i++) same &= (o2[i] == o[i]);
        CHECK(same);
    }
    // PSG square wave (duty 50%) and noise
    {
        Snd t;
        t.channel(8, 127 | (64 << 16) | (3 << 24) | (3u << 29), 0, 0x10000 - 512, 0, 0);
        auto o = t.run(16);
        int highs = 0, lows = 0;
        for (int i = 0; i < 8; i++) { if (o[2 * i] > 0) highs++; else lows++; }
        CHECK_EQ(highs, 4); CHECK_EQ(lows, 4);
        for (int i = 0; i < 8; i++) CHECK_EQ(o[2 * i] > 0, o[2 * (i + 8)] > 0);   // period of 8 samples

        Snd n;
        n.channel(14, 127 | (64 << 16) | (3u << 29), 0, 0x10000 - 512, 0, 0);
        auto no = n.run(64);
        int pos = 0, neg = 0; for (int i = 0; i < 64; i++) (no[2 * i] > 0 ? pos : neg)++;
        CHECK(pos > 10 && neg > 10);
        CHECK(no[0] < 0 && no[2] < 0);                             // LFSR starts 0x7FFF: first outputs are low
        Snd bad;   // PSG/noise only exist on channels 8-15
        bad.channel(3, 127 | (64 << 16) | (3u << 29), 0, 0x10000 - 512, 0, 0);
        CHECK(!(bad.s.bus7.read32(IO + 0x430) & 0x80000000u));
    }
    // output rate: one stereo sample per 1024 ARM7 cycles = ~547 per video frame
    {
        Snd t;
        t.s.runFrame();
        std::vector<int16_t> buf(2000);
        size_t n = t.s.readAudio(buf.data(), 1000);
        CHECK(n >= 546 && n <= 548);
    }
}

void testSaveHandling() {
    auto makeRom = [](const char* code, const char* tag) {
        std::vector<uint8_t> rom(0x1000, 0);
        std::memcpy(&rom[12], code, 4);
        uint32_t a[] = {0x200, 0x02000000, 0x02000000, 0x10, 0x400, 0x02380000, 0x02380000, 0x10};
        std::memcpy(&rom[0x20], &a[0], 16); std::memcpy(&rom[0x30], &a[4], 16);
        if (tag) std::memcpy(&rom[0x300], tag, std::strlen(tag));
        return rom;
    };
    {   // Pokemon Black 2: flash from the game table; existing save contents are loaded
        Emulator e; e.setLogHandler([](const std::string&) {});
        std::vector<uint8_t> save(512 * 1024, 0xFF); save[1234] = 0x42;
        e.loadSave(save);
        CHECK(e.loadRom(makeRom("IREO", nullptr)) == RomError::None);
        CHECK(e.saveDescription() == "Flash 512 KB");
        CHECK_EQ(e.saveData()[1234], 0x42);
        CHECK(!e.saveDirty());
    }
    {   // detection from an SDK string, no save file
        Emulator e; e.setLogHandler([](const std::string&) {});
        CHECK(e.loadRom(makeRom("ABCD", "FLASH_V120")) == RomError::None);
        CHECK(e.saveDescription() == "Flash 256 KB");
    }
    {   // explicit override and the "no chip" case
        Emulator e; e.setLogHandler([](const std::string&) {});
        e.setSaveType(SaveKind::Eeprom, 8192);
        CHECK(e.loadRom(makeRom("ABCD", nullptr)) == RomError::None);
        CHECK(e.saveDescription() == "EEPROM 8 KB");
        Emulator n; n.setLogHandler([](const std::string&) {});
        CHECK(n.loadRom(makeRom("ABCD", nullptr)) == RomError::None);
        CHECK(n.saveDescription() == "no backup memory");
    }
}


void testDiagnosticsAndCompat() {
    // Huffman decompress (SWI 0x13): 8-bit symbols 'A'=0, 'B'=1; stream 0,1,1,0,0,0,1,0 -> "ABBAAABA"
    {
        NdsSystem s; park(s);
        s.cpu7.reset(0x02000000);
        s.cpu7.setCpsr(0xD3); s.cpu7.r[13] = 0x0380FFDC; s.cpu7.setCpsr(0xD2); s.cpu7.r[13] = 0x0380FFB0; s.cpu7.setCpsr(0x1F); s.cpu7.r[13] = 0x0380FF00;
        s.bus7.write32(0x02001000, 0x28 | (8 << 8));
        s.bus7.write8(0x02001004, 0x01); s.bus7.write8(0x02001005, 0xC0); s.bus7.write8(0x02001006, 'A'); s.bus7.write8(0x02001007, 'B');
        s.bus7.write32(0x02001008, 0x62000000);
        s.cpu7.r[0] = 0x02001000; s.cpu7.r[1] = 0x02002000;
        s.bus7.write32(0x02000000, 0xEF130000); s.bus7.write32(0x02000004, 0xEAFFFFFE);
        s.runCycles(2000);
        const char* want = "ABBAAABA";
        bool ok = true; for (int i = 0; i < 8; i++) ok &= s.bus7.read8(0x02002000 + i) == (uint32_t)want[i];
        CHECK(ok);
    }
    // undefined instruction, unmapped access and Wi-Fi access are reported once; diagnose() lists them
    {
        NdsSystem s; park(s);
        std::vector<std::string> log;
        s.log = [&](const std::string& m) { log.push_back(m); };
        s.cpu7.reset(0x02000000); s.cpu7.setCpsr(0x1F);
        s.bus7.write32(0x02000000, 0xE6000010);             // undefined encoding
        s.runCycles(200);
        s.bus7.read32(0x08000000);                           // GBA slot: nothing there
        CHECK_EQ(s.bus7.read16(0x04800000), 0xC340);         // Wi-Fi chip ID
        std::string d = s.diagnose();
        CHECK(d.find("undefined ARM instruction 0xE6000010") != std::string::npos);
        CHECK(d.find("unmapped memory at 0x08000000") != std::string::npos);
        CHECK(d.find("Wi-Fi") != std::string::npos);
        CHECK(d.find("--- ARM9 ---") != std::string::npos && d.find("--- ARM7 ---") != std::string::npos);
        CHECK(d.find("hardware-register accesses") != std::string::npos);
        bool sawUndef = false; for (auto& m : log) if (m.find("undefined ARM instruction") != std::string::npos) sawUndef = true;
        CHECK(sawUndef);
        // Wi-Fi baseband ID read-back through the command interface
        s.bus7.write16(0x04800158, 0x6000);                  // read baseband register 0
        CHECK_EQ(s.bus7.read16(0x0480015C), 0x6D);
        CHECK_EQ(s.bus7.read16(0x0480015E), 0);              // not busy
    }
    // the hottest-address profiler finds a spin loop
    {
        NdsSystem s; s.cpu9.halted = true;
        s.cpu7.reset(0x02000000); s.cpu7.setCpsr(0x1F);
        s.bus7.write32(0x02000000, 0xEAFFFFFE);              // B .
        s.runFrame();
        std::string d = s.diagnose();
        CHECK(d.find("02000000") != std::string::npos);
    }
}


void testSoundTablesAndTrace() {
    NdsSystem s; park(s);
    s.cpu7.reset(0x02000000);
    s.cpu7.setCpsr(0xD3); s.cpu7.r[13] = 0x0380FFDC; s.cpu7.setCpsr(0xD2); s.cpu7.r[13] = 0x0380FFB0; s.cpu7.setCpsr(0x1F); s.cpu7.r[13] = 0x0380FF00;
    auto swi = [&](int num, uint32_t arg) {
        s.cpu7.setCpsr(0x1F); s.cpu7.r[0] = arg;
        s.bus7.write32(0x02000000, 0xEF000000u | ((uint32_t)num << 16)); s.bus7.write32(0x02000004, 0xEAFFFFFE);
        s.cpu7.r[15] = 0x02000000 + 8;
        s.runCycles(300);
        return s.cpu7.r[0];
    };
    CHECK_EQ(swi(0x1B, 0), 0); CHECK_EQ(swi(0x1B, 1), 59); CHECK(swi(0x1B, 767) > 0xFF00);          // pitch table
    CHECK_EQ(swi(0x1A, 0), 0); CHECK_EQ(swi(0x1A, 1), 804);                                         // sine table
    CHECK_EQ(swi(0x1C, 723), 127); CHECK_EQ(swi(0x1C, 0), 0); CHECK(swi(0x1C, 723 - 8) < 127);       // volume table

    // geometry FIFO interrupt: with IRQ mode "empty", writing a command raises IF bit 21 once the engine "drains"
    NdsSystem g; park(g);
    g.bus9.write32(0x04000600, 2u << 30);
    g.bus9.write32(0x04000214, 1u << 21);                     // acknowledge the immediate one
    CHECK_EQ(g.bus9.read32(0x04000214) & (1u << 21), 0);
    g.bus9.write32(0x04000400, 0x10); g.bus9.write32(0x04000400, 1);   // MTX_MODE
    g.runCycles(4096);
    CHECK_EQ(g.bus9.read32(0x04000214) & (1u << 21), 1u << 21);

    // the report includes an instruction-level trace of a spin loop
    NdsSystem t; t.cpu9.halted = true;
    t.cpu7.reset(0x02000000); t.cpu7.setCpsr(0x1F);
    t.bus7.write32(0x02000000, 0xE5901000);                    // LDR r1,[r0]  (r0 = 0x02000100)
    t.bus7.write32(0x02000004, 0xE3510000);                    // CMP r1,#0
    t.bus7.write32(0x02000008, 0x0AFFFFFC);                    // BEQ 0x02000000
    t.cpu7.r[0] = 0x02000100;
    t.runCycles(1000);
    std::string d = t.diagnose();
    CHECK(d.find("ARM7 micro-trace") != std::string::npos);
    CHECK(d.find("02000000  E5901000") != std::string::npos);
    CHECK(d.find("R32 02000100 -> 00000000") != std::string::npos);   // the polled address and its value
}


// Regression: NitroSDK (Pokemon Platinum, Mario Kart DS) sends WREN then RDSR to the firmware and loops until WEL is set.
void testFirmwareFlashWriteEnable() {
    SpiBus f;
    auto rdsr = [&]() { f.transfer(1, 0x05, true); return f.transfer(1, 0, false); };
    CHECK_EQ(rdsr(), 0x00);
    f.transfer(1, 0x06, false);                    // WREN
    CHECK_EQ(rdsr(), 0x02);                        // WEL set, never busy
    f.transfer(1, 0x04, false);                    // WRDI
    CHECK_EQ(rdsr(), 0x00);
    f.transfer(1, 0x06, false);
    f.transfer(1, 0x0A, true); f.transfer(1, 0x00, true); f.transfer(1, 0x10, true); f.transfer(1, 0x00, true);
    f.transfer(1, 0xAB, true); f.transfer(1, 0xCD, false);   // page write
    CHECK_EQ(rdsr(), 0x00);                        // WEL consumed by the write
    f.transfer(1, 0x03, true); f.transfer(1, 0x00, true); f.transfer(1, 0x10, true); f.transfer(1, 0x00, true);
    uint8_t a = f.transfer(1, 0, true), b = f.transfer(1, 0, false);
    CHECK_EQ(a, 0xAB); CHECK_EQ(b, 0xCD);
    f.transfer(1, 0x0A, true); f.transfer(1, 0x00, true); f.transfer(1, 0x20, true); f.transfer(1, 0x00, true);
    f.transfer(1, 0x11, false);                    // without WREN: ignored
    f.transfer(1, 0x03, true); f.transfer(1, 0x00, true); f.transfer(1, 0x20, true); f.transfer(1, 0x00, true);
    CHECK_EQ(f.transfer(1, 0, false), 0xFF);
}

void testRtcGameWrite() {
    // When the game sets the clock, time must continue from the value it wrote; the emulated uptime must not be added again
    Rtc r; r.setLocalTime(2020, 1, 1, 0, 0, 0);
    auto bitOut = [&](int bit) { r.write(0x10 | 4 | bit); r.write(0x10 | 4 | 2 | bit); };
    auto sendByte = [&](uint8_t b) { for (int i = 0; i < 8; i++) bitOut((b >> i) & 1); };
    r.setElapsed(1000.0);                                              // game has been running for 1000 s
    r.write(0x10); r.write(0x10 | 4);
    sendByte(0x60 | (2 << 1));                                         // write date/time
    const uint8_t dt[7] = {0x30, 0x06, 0x15, 0x02, 0x10, 0x30, 0x00};  // 2030-06-15 10:30:00
    for (uint8_t b : dt) sendByte(b);
    r.write(0x10);                                                     // CS low
    r.setElapsed(1000.0);                                              // next access, same uptime
    r.write(0x10); r.write(0x10 | 4);
    sendByte(0x60 | (2 << 1) | 1);                                     // read date/time
    uint8_t out[7] = {};
    for (int b = 0; b < 7; b++) for (int i = 0; i < 8; i++) { r.write(4 | 2); r.write(4); out[b] |= (uint8_t)((r.read() & 1) << i); }
    CHECK_EQ(out[0], 0x30); CHECK_EQ(out[1], 0x06); CHECK_EQ(out[2], 0x15);
    CHECK_EQ(out[4], 0x10); CHECK_EQ(out[5], 0x30);
    CHECK(out[6] <= 0x01);                                             // 10:30:00, not 10:46:40
}

void testRtcCommandForms() {
    // The SDK may send the command byte in either bit order (0x65 or its reverse 0xA6); the DATA is LSB-first in both
    auto readDate = [](uint8_t cmdByte, uint8_t out[7]) {
        Rtc r; r.setLocalTime(2026, 12, 14, 22, 53, 52);
        auto bitOut = [&](int bit) { r.write(0x10 | 4 | bit); r.write(0x10 | 4 | 2 | bit); };
        r.write(0x10); r.write(0x10 | 4);
        for (int i = 0; i < 8; i++) bitOut((cmdByte >> i) & 1);
        for (int b = 0; b < 7; b++) { out[b] = 0; for (int i = 0; i < 8; i++) { r.write(4 | 2); r.write(4); out[b] |= (uint8_t)((r.read() & 1) << i); } }
    };
    uint8_t a[7], b[7];
    readDate(0x65, a);        // command in the form 0110 1 010 (LSB-first)
    readDate(0xA6, b);        // the same command bit-reversed
    CHECK_EQ(a[0], 0x26); CHECK_EQ(a[1], 0x12); CHECK_EQ(a[2], 0x14); CHECK_EQ(a[4], 0x22); CHECK_EQ(a[5], 0x53);
    for (int i = 0; i < 7; i++) CHECK_EQ(a[i], b[i]);   // identical data, not bit-reversed
}

void testSoundCapture() {
    // Capture 0 records the left mixer (silence here) into RAM, one-shot, 16-bit; the busy bit clears when it is done.
    NdsSystem s; park(s);
    s.bus7.write16(IO + 0x500, 0x8000 | 0x7F);
    for (int i = 0; i < 16; i++) s.bus7.write16(0x02000000 + 2 * i, 0x5555);
    s.bus7.write16(IO + 0x418, 0xFE00);                          // channel 1 timer: 512 ticks per sample = one capture sample per tick
    s.bus7.write32(IO + 0x510, 0x02000000);
    s.bus7.write16(IO + 0x514, 8);                               // 8 words = 16 samples
    s.bus7.write8(IO + 0x508, 0x80 | 0x04);                      // start, one-shot
    CHECK_EQ(s.bus7.read8(IO + 0x508) & 0x80, 0x80);
    s.runFrame();
    CHECK_EQ(s.bus7.read8(IO + 0x508) & 0x80, 0);                // finished
    bool zeros = true; for (int i = 0; i < 16; i++) zeros &= s.bus7.read16(0x02000000 + 2 * i) == 0;
    CHECK(zeros);                                                // old data overwritten by the captured silence
    // looping capture keeps running
    s.bus7.write8(IO + 0x508, 0x80);
    s.runFrame();
    CHECK_EQ(s.bus7.read8(IO + 0x508) & 0x80, 0x80);
}

} // namespace

void runPeripheralTests() {
    testBackupChips();
    testAuxSpiBackup();
    testSpi();
    testFirmwareFlashWriteEnable();
    testUserSettingsAtBoot();
    testRtc();
    testSound();
    testSaveHandling();
    testDiagnosticsAndCompat();
    testSoundTablesAndTrace();
    testSoundCapture();
    testRtcGameWrite();
    testRtcCommandForms();
}
