// Hardware-level tests: scheduler, LCD timing, IRQs, timers, DMA, IPC, cartridge, math, HLE BIOS.
#include <cstring>
#include <initializer_list>
#include <vector>
#include "check.h"
#include "dsemu/emulator.h"
#include "system.h"

using namespace dsemu;

namespace {

constexpr uint32_t IO = 0x04000000;

// A system with the ARM9 parked (halted) and the ARM7 ready to run code placed in main RAM.
struct Rig {
    NdsSystem s;
    Rig() {
        s.cpu9.halted = true;
        s.cpu7.reset(0x02000000);
        s.cpu7.setCpsr(0xD3); s.cpu7.r[13] = 0x0380FFDC;   // stacks as left by the BIOS
        s.cpu7.setCpsr(0xD2); s.cpu7.r[13] = 0x0380FFB0;
        s.cpu7.setCpsr(0x1F); s.cpu7.r[13] = 0x0380FF00;   // SYS mode, IRQs enabled
    }
    void put(uint32_t addr, std::initializer_list<uint32_t> words) { for (auto w : words) { s.bus7.write32(addr, w); addr += 4; } }
};

void parkBoth(NdsSystem& s) { s.cpu9.halted = true; s.cpu7.halted = true; }

void testTimers() {
    NdsSystem s; parkBoth(s);
    s.bus9.write16(IO + 0x100, 0xFFF0);   // reload
    s.bus9.write16(IO + 0x102, 0x00C0);   // enable + IRQ, prescaler /1
    s.runCycles(10);                      // 10 units = 5 timer ticks
    CHECK_EQ(s.bus9.read16(IO + 0x100), 0xFFF5);
    CHECK_EQ(s.bus9.read32(IO + 0x214) & 8, 0);
    s.runCycles(40);                      // 25 ticks total: overflow after 16, then 9 more
    CHECK_EQ(s.bus9.read32(IO + 0x214) & 8, 8);
    CHECK_EQ(s.bus9.read16(IO + 0x100), 0xFFF9);

    // Prescaler /64: one tick per 128 units
    NdsSystem p; parkBoth(p);
    p.bus7.write16(IO + 0x104, 0);        // timer1 reload 0
    p.bus7.write16(IO + 0x106, 0x0081);   // enable, /64
    p.runCycles(128 * 5 + 3);
    CHECK_EQ(p.bus7.read16(IO + 0x104), 5);

    // Cascade: timer0 overflows every tick, timer1 counts overflows
    NdsSystem c; parkBoth(c);
    c.bus9.write16(IO + 0x100, 0xFFFF);
    c.bus9.write16(IO + 0x104, 0x0000);
    c.bus9.write16(IO + 0x106, 0x0084);   // enable + count-up
    c.bus9.write16(IO + 0x102, 0x0080);
    c.runCycles(20);
    CHECK_EQ(c.bus9.read16(IO + 0x104), 10);

    // Disabling freezes the counter
    c.bus9.write16(IO + 0x102, 0x0000);
    uint32_t frozen = c.bus9.read16(IO + 0x100);
    c.runCycles(100);
    CHECK_EQ(c.bus9.read16(IO + 0x100), frozen);
}

void testLcdTiming() {
    NdsSystem s; parkBoth(s);
    s.bus9.write16(IO + 0x004, 0x0008);   // VBlank IRQ enable
    const uint64_t line = 4260;
    s.runCycles(192 * line - 1);
    CHECK_EQ(s.bus9.read16(IO + 0x006), 191);
    CHECK_EQ(s.bus9.read32(IO + 0x214) & 1, 0);
    CHECK_EQ(s.bus9.read16(IO + 0x004) & 1, 0);
    s.runCycles(1);
    CHECK_EQ(s.bus9.read16(IO + 0x006), 192);
    CHECK_EQ(s.bus9.read32(IO + 0x214) & 1, 1);
    CHECK_EQ(s.bus9.read16(IO + 0x004) & 1, 1);
    CHECK_EQ(s.bus7.read32(IO + 0x214) & 1, 0);   // ARM7 didn't enable it

    // HBlank flag appears 256 dots into a line
    NdsSystem h; parkBoth(h);
    h.runCycles(3071); CHECK_EQ(h.bus9.read16(IO + 0x004) & 2, 0);
    h.runCycles(1);    CHECK_EQ(h.bus9.read16(IO + 0x004) & 2, 2);

    // VCOUNT match IRQ on line 10
    NdsSystem v; parkBoth(v);
    v.bus9.write16(IO + 0x004, 0x0020 | (10 << 8));
    v.runCycles(10 * line);
    CHECK_EQ(v.bus9.read32(IO + 0x214) & 4, 4);
    CHECK_EQ(v.bus9.read16(IO + 0x004) & 4, 4);

    // A full frame is 263 lines
    NdsSystem f; parkBoth(f);
    f.runFrame();
    CHECK_EQ(f.now(), 263 * line);
    CHECK_EQ(f.vcount(), 0);
}

// ARM7 program: install IRQ handler, enable VBlank IRQ, spin. Handler counts at 0x02000200.
void testIrqDelivery() {
    Rig t;
    t.put(0x02000000, { 0xE3A00301, 0xE3A01402, 0xE3811C01, 0xE3A02638, 0xE3822A0F /*ORR r2,r2,#0xF000*/, 0xE5821FFC,
                        0xE3A03001, 0xE5803208, 0xE5803210, 0xE3A03008, 0xE1C030B4,
                        0xE10F3000, 0xE3C33080, 0xE121F003, 0xEAFFFFFE });
    t.put(0x02000100, { 0xE3A00301, 0xE3A01001, 0xE5801214, 0xE3A02402, 0xE3822C02,
                        0xE5923000, 0xE2833001, 0xE5823000, 0xE12FFF1E });
    t.s.runFrame();
    CHECK_EQ(t.s.bus7.read32(0x02000200), 1);
    t.s.runFrame();
    CHECK_EQ(t.s.bus7.read32(0x02000200), 2);
    CHECK_EQ(t.s.cpu7.cpsrValue() & 0x1F, 0x1F);   // back in SYS mode after the handler returned
    CHECK_EQ(t.s.cpu7.pc(), 0x02000038);           // ...and parked in the main loop, not somewhere random
    CHECK_EQ(t.s.cpu7.r[13], 0x0380FF00);
}

// VBlankIntrWait (SWI 5) with a handler that sets the BIOS flag word.
void testVBlankIntrWait() {
    Rig t;
    t.put(0x02000000, { 0xE3A00301, 0xE3A01402, 0xE3811C01, 0xE3A02638, 0xE3822A0F /*ORR r2,r2,#0xF000*/, 0xE5821FFC,
                        0xE3A03001, 0xE5803208, 0xE5803210, 0xE3A03008, 0xE1C030B4,
                        0xE10F3000, 0xE3C33080, 0xE121F003,
                        0xEF050000,   // SWI VBlankIntrWait
                        0xE2855001,   // ADD r5,r5,#1
                        0xEAFFFFFC }); // B back to the SWI
    t.put(0x02000100, { 0xE3A00301, 0xE3A01001, 0xE5801214,            // ack IF
                        0xE3A02638, 0xE3822CFF, 0xE38220F8,            // r2 = 0x0380FFF8 (BIOS flag word)
                        0xE5923000, 0xE3833001, 0xE5823000, 0xE12FFF1E });
    for (int i = 1; i <= 3; i++) {
        t.s.runFrame();
        CHECK_EQ(t.s.cpu7.r[5], i);
    }
}

// Regression (Black 2 / Platinum / Mario Kart / NSMB hang once 3D draws): the SDK's GX DMA chunker clears the geometry-FIFO
// request right after starting each chunk. The request must be re-asserted by later FIFO pops, or the chain stalls forever.
void testGeometryFifoIrqReasserts() {
    NdsSystem s; parkBoth(s);
    s.bus9.write32(IO + 0x210, 1u << 21);                // IE: geometry FIFO
    s.bus9.write32(IO + 0x600, 1u << 30);                // IRQ when under half full
    s.bus9.write32(IO + 0x214, 1u << 21);                // acknowledge the immediate request
    for (int i = 0; i < 112; i++) s.bus9.write32(IO + 0x400, 0);   // one DMA chunk worth of NOPs
    s.runCycles(2500);
    CHECK_EQ(s.bus9.read32(IO + 0x214) & (1u << 21), 1u << 21);   // popped words raised it
    s.bus9.write32(IO + 0x214, 1u << 21);                // software clears the request (OS_ResetRequestIrqMask)
    s.runCycles(2500);
    CHECK_EQ(s.bus9.read32(IO + 0x214) & (1u << 21), 1u << 21);   // still more words to pop: raised again
    s.bus9.write32(IO + 0x214, 1u << 21);
    s.runCycles(20000);                                  // FIFO fully drained: nothing more to announce
    s.bus9.write32(IO + 0x214, 1u << 21);
    s.runCycles(5000);
    CHECK_EQ(s.bus9.read32(IO + 0x214) & (1u << 21), 0);
}

void testDma() {
    NdsSystem s; parkBoth(s);
    for (int i = 0; i < 4; i++) s.bus9.write32(0x02001000 + 4 * i, 0x11110000 + i);
    s.bus9.write32(IO + 0xD4, 0x02001000);
    s.bus9.write32(IO + 0xD8, 0x02002000);
    s.bus9.write32(IO + 0xDC, 4 | (1u << 26) | (1u << 30) | (1u << 31));   // 4 words, IRQ, enable
    for (int i = 0; i < 4; i++) CHECK_EQ(s.bus9.read32(0x02002000 + 4 * i), 0x11110000 + i);
    CHECK_EQ(s.bus9.read32(IO + 0xDC) >> 31, 0);          // enable bit cleared
    // The completion IRQ is raised after the transfer time, not inside the store that started the DMA: code that sets a
    // 'busy' flag right after starting a DMA must run before the handler that clears it (Pokemon Platinum GX DMA).
    CHECK_EQ(s.bus9.read32(IO + 0x214) & (1 << 11), 0);
    s.runCycles(200);
    CHECK_EQ(s.bus9.read32(IO + 0x214) & (1 << 11), 1 << 11);

    // 16-bit fill (fixed source)
    s.bus9.write16(0x02003000, 0xABCD);
    s.bus9.write32(IO + 0xB0, 0x02003000);
    s.bus9.write32(IO + 0xB4, 0x02004000);
    s.bus9.write32(IO + 0xB8, 3 | (2u << 23) | (1u << 31));
    CHECK_EQ(s.bus9.read16(0x02004000), 0xABCD);
    CHECK_EQ(s.bus9.read16(0x02004004), 0xABCD);
    CHECK_EQ(s.bus9.read16(0x02004006), 0);

    // ARM7 DMA with decrementing destination
    s.bus7.write32(0x02005000, 0xAAAA0001); s.bus7.write32(0x02005004, 0xAAAA0002);
    s.bus7.write32(IO + 0xB0, 0x02005000);
    s.bus7.write32(IO + 0xB4, 0x02006004);
    s.bus7.write32(IO + 0xB8, 2 | (1u << 26) | (1u << 21) | (1u << 31));
    CHECK_EQ(s.bus7.read32(0x02006004), 0xAAAA0001);
    CHECK_EQ(s.bus7.read32(0x02006000), 0xAAAA0002);

    // VBlank-timed DMA with repeat fires once per frame
    NdsSystem v; parkBoth(v);
    v.bus9.write32(0x02001000, 1);
    v.bus9.write32(IO + 0xD4, 0x02001000);
    v.bus9.write32(IO + 0xD8, 0x02001100);
    v.bus9.write32(IO + 0xDC, 1 | (2u << 21) | (2u << 23) | (1u << 25) | (1u << 26) | (1u << 27) | (1u << 31));  // fixed/fixed, vblank, repeat
    CHECK_EQ(v.bus9.read32(0x02001100), 0);
    v.runCycles(192 * 4260);
    CHECK_EQ(v.bus9.read32(0x02001100), 1);
    CHECK_EQ(v.bus9.read32(IO + 0xDC) >> 31, 1);          // still armed
}

void testIpc() {
    NdsSystem s; parkBoth(s);
    s.bus9.write16(IO + 0x184, 0x8000);              // ARM9: enable FIFO
    s.bus7.write16(IO + 0x184, 0x8000 | 0x0400);     // ARM7: enable + IRQ when receive FIFO not empty
    CHECK_EQ(s.bus7.read16(IO + 0x184) & 0x100, 0x100);   // receive FIFO empty
    s.bus9.write32(IO + 0x188, 0xDEADBEEF);
    s.bus9.write32(IO + 0x188, 0x12345678);
    CHECK_EQ(s.bus7.read32(IO + 0x214) & (1 << 18), 1 << 18);
    CHECK_EQ(s.bus7.read16(IO + 0x184) & 0x100, 0);
    CHECK_EQ(s.bus7.read32(0x04100000), 0xDEADBEEF);
    CHECK_EQ(s.bus7.read32(0x04100000), 0x12345678);
    CHECK_EQ(s.bus7.read16(IO + 0x184) & 0x100, 0x100);
    CHECK_EQ(s.bus9.read16(IO + 0x184) & 1, 1);      // ARM9 send FIFO empty again

    // Full FIFO sets the error flag
    for (int i = 0; i < 17; i++) s.bus9.write32(IO + 0x188, i);
    CHECK_EQ(s.bus9.read16(IO + 0x184) & 2, 2);
    CHECK_EQ(s.bus9.read16(IO + 0x184) & 0x4000, 0x4000);
    s.bus9.write16(IO + 0x184, 0x8000 | 0x4000);     // acknowledge
    CHECK_EQ(s.bus9.read16(IO + 0x184) & 0x4000, 0);

    // IPCSYNC
    NdsSystem y; parkBoth(y);
    y.bus7.write16(IO + 0x180, 0x4000);              // ARM7 allows sync IRQ
    y.bus9.write16(IO + 0x180, 0x2500);              // ARM9: output 5, send IRQ
    CHECK_EQ(y.bus7.read16(IO + 0x180) & 0xF, 5);
    CHECK_EQ(y.bus7.read32(IO + 0x214) & (1 << 16), 1 << 16);
}

void testCartridge() {
    std::vector<uint8_t> rom(0x10000);
    for (size_t i = 0; i < rom.size(); i++) rom[i] = (uint8_t)(i * 7 + (i >> 8));
    std::memset(rom.data(), 0, 0x200);
    uint32_t a[] = {0x200, 0x02000000, 0x02000000, 0x10, 0x400, 0x02380000, 0x02380000, 0x10};
    std::memcpy(&rom[0x20], &a[0], 16); std::memcpy(&rom[0x30], &a[4], 16);
    RomHeader hdr;
    CHECK(parseRomHeader(rom, hdr) == RomError::None);
    NdsSystem s;
    s.loadCartridge(rom, hdr);
    parkBoth(s);

    // Normal-mode read (0xB7) of a 0x200-byte block at 0x8200
    const uint8_t cmd[8] = {0xB7, 0x00, 0x00, 0x82, 0x00, 0x00, 0x00, 0x00};
    for (int i = 0; i < 8; i++) s.bus9.write8(IO + 0x1A8 + i, cmd[i]);
    s.bus9.write16(IO + 0x1A0, 0x4000);                   // IRQ when transfer completes
    s.bus9.write32(IO + 0x1A4, (1u << 31) | (1u << 24));
    CHECK_EQ(s.bus9.read32(IO + 0x1A4) >> 23 & 1, 1);     // word ready
    bool ok = true;
    for (int i = 0; i < 128; i++) {
        uint32_t w = s.bus9.read32(0x04100010), e;
        std::memcpy(&e, &rom[0x8200 + 4 * i], 4);
        ok &= (w == e);
    }
    CHECK(ok);
    CHECK_EQ(s.bus9.read32(IO + 0x1A4) >> 31, 0);          // finished
    CHECK_EQ(s.bus9.read32(IO + 0x214) & (1 << 19), 1 << 19);

    // Chip ID
    const uint8_t id[8] = {0x90, 0, 0, 0, 0, 0, 0, 0};
    for (int i = 0; i < 8; i++) s.bus9.write8(IO + 0x1A8 + i, id[i]);
    s.bus9.write32(IO + 0x1A4, (1u << 31) | (7u << 24));
    CHECK_EQ(s.bus9.read32(0x04100010), 0x00001FC2);

    // Cart-timed DMA pulls the whole block into RAM
    for (int i = 0; i < 8; i++) s.bus9.write8(IO + 0x1A8 + i, cmd[i]);
    s.bus9.write32(IO + 0xD4, 0x04100010);
    s.bus9.write32(IO + 0xD8, 0x02100000);
    s.bus9.write32(IO + 0xDC, 128 | (1u << 26) | (2u << 23) | (5u << 27) | (1u << 31));
    s.bus9.write32(IO + 0x1A4, (1u << 31) | (1u << 24));
    bool dmaOk = true;
    for (int i = 0; i < 128; i++) { uint32_t e; std::memcpy(&e, &rom[0x8200 + 4 * i], 4); dmaOk &= s.bus9.read32(0x02100000 + 4 * i) == e; }
    CHECK(dmaOk);

    // Regression (Mario Kart DS / NSMB / Pokemon overlays): one DMA spanning several card blocks must be paced by the
    // card. The second block must land after the first, not read 0xFFFFFFFF filler.
    s.bus9.write32(IO + 0xD4, 0x04100010);
    s.bus9.write32(IO + 0xD8, 0x02200000);
    s.bus9.write32(IO + 0xDC, 256 | (1u << 26) | (2u << 23) | (5u << 27) | (1u << 31));
    for (int blk = 0; blk < 2; blk++) {
        const uint8_t c2[8] = {0xB7, 0x00, 0x00, (uint8_t)(0x82 + 2 * blk), 0x00, 0x00, 0x00, 0x00};
        for (int i = 0; i < 8; i++) s.bus9.write8(IO + 0x1A8 + i, c2[i]);
        s.bus9.write32(IO + 0x1A4, (1u << 31) | (1u << 24));
    }
    bool multiOk = true;
    for (int i = 0; i < 256; i++) { uint32_t e; std::memcpy(&e, &rom[0x8200 + 4 * i], 4); multiOk &= s.bus9.read32(0x02200000 + 4 * i) == e; }
    CHECK(multiOk);
    CHECK_EQ(s.bus9.read32(IO + 0xDC) >> 31, 0);             // channel done after the last block

    // Regression (Pokemon Diamond/Platinum hang after the title screen): the SDK streams card data with a REPEATING DMA of
    // length 1 (cnt=AF000001: 32-bit, repeat, fixed source, timing 5). Every card word must re-trigger it.
    s.bus9.write32(IO + 0xD4, 0x04100010);
    s.bus9.write32(IO + 0xD8, 0x02300000);
    s.bus9.write32(IO + 0xDC, 0xAF000001);
    for (int i = 0; i < 8; i++) s.bus9.write8(IO + 0x1A8 + i, cmd[i]);
    s.bus9.write32(IO + 0x1A4, (1u << 31) | (1u << 24));
    bool repOk = true;
    for (int i = 0; i < 128; i++) { uint32_t e; std::memcpy(&e, &rom[0x8200 + 4 * i], 4); repOk &= s.bus9.read32(0x02300000 + 4 * i) == e; }
    CHECK(repOk);
    CHECK_EQ(s.bus9.read32(IO + 0x1A4) >> 31, 0);            // card transfer ended: all 128 words were consumed by the DMA

    // Direct boot placed the header copy and binaries
    CHECK_EQ(s.bus9.read32(0x027FFE20), 0x200);
    CHECK_EQ(s.bus9.read32(0x027FFC40) & 0xFFFF, 1);
}

void testMath() {
    NdsSystem s; parkBoth(s);
    s.bus9.write16(IO + 0x280, 0);
    s.bus9.write32(IO + 0x290, 100);
    s.bus9.write32(IO + 0x298, 7);
    CHECK_EQ(s.bus9.read32(IO + 0x2A0), 14);
    CHECK_EQ(s.bus9.read32(IO + 0x2A8), 2);
    s.bus9.write32(IO + 0x290, (uint32_t)-100);
    CHECK_EQ(s.bus9.read32(IO + 0x2A0), (uint32_t)-14);
    CHECK_EQ(s.bus9.read32(IO + 0x2A8), (uint32_t)-2);

    s.bus9.write16(IO + 0x280, 1);                       // 64 / 32
    s.bus9.write32(IO + 0x290, 0); s.bus9.write32(IO + 0x294, 1);
    s.bus9.write32(IO + 0x298, 3);
    CHECK_EQ(s.bus9.read32(IO + 0x2A0), 0x55555555);
    CHECK_EQ(s.bus9.read32(IO + 0x2A8), 1);

    s.bus9.write32(IO + 0x298, 0);                       // divide by zero
    CHECK_EQ(s.bus9.read16(IO + 0x280) & 0x4000, 0x4000);

    s.bus9.write16(IO + 0x2B0, 0);
    s.bus9.write32(IO + 0x2B8, 1000000);
    CHECK_EQ(s.bus9.read32(IO + 0x2B4), 1000);
    s.bus9.write16(IO + 0x2B0, 1);                       // 64-bit
    s.bus9.write32(IO + 0x2B8, 0); s.bus9.write32(IO + 0x2BC, 0x10000);   // 2^48
    CHECK_EQ(s.bus9.read32(IO + 0x2B4), 1u << 24);
}

void testHleSwis() {
    Rig t;
    t.put(0x02000000, { 0xE3A00064, 0xE3A01007, 0xEF090000, 0xEAFFFFFE });   // MOV r0,#100; MOV r1,#7; SWI Div
    t.s.runCycles(400);
    CHECK_EQ(t.s.cpu7.r[0], 14); CHECK_EQ(t.s.cpu7.r[1], 2); CHECK_EQ(t.s.cpu7.r[3], 14);

    // Thumb SWI numbering: MOVS r0,#100; MOVS r1,#7; SWI 9; B .
    Rig th;
    th.s.cpu7.reset(0x02000000); th.s.cpu7.setCpsr(0x3F); th.s.cpu7.r[15] = 0x02000004;
    th.s.bus7.write16(0x02000000, 0x2064); th.s.bus7.write16(0x02000002, 0x2107);
    th.s.bus7.write16(0x02000004, 0xDF09); th.s.bus7.write16(0x02000006, 0xE7FE);
    th.s.runCycles(400);
    CHECK_EQ(th.s.cpu7.r[0], 14);
    CHECK(th.s.cpu7.thumb());

    // LZ77: "A" literal + back-reference (len 7, disp 1) => 8 x 'A'
    Rig z;
    const uint8_t lz[] = {0x10, 0x08, 0x00, 0x00, 0x40, 'A', 0x40, 0x00};
    for (int i = 0; i < 8; i++) z.s.bus7.write8(0x02001000 + i, lz[i]);
    const uint8_t rl[] = {0x30, 0x08, 0x00, 0x00, 0x85, 'B'};
    for (int i = 0; i < 6; i++) z.s.bus7.write8(0x02001100 + i, rl[i]);
    z.s.cpu7.r[0] = 0x02001000; z.s.cpu7.r[1] = 0x02000800;      // source, destination
    z.put(0x02000000, { 0xEF110000 /*SWI LZ77UnComp*/, 0xEAFFFFFE });
    z.s.runCycles(2000);
    bool lzOk = true;
    for (int i = 0; i < 8; i++) lzOk &= z.s.bus7.read8(0x02000800 + i) == 'A';
    CHECK(lzOk);
    CHECK_EQ(z.s.bus7.read8(0x02000808), 0);

    Rig r;
    for (int i = 0; i < 6; i++) r.s.bus7.write8(0x02001100 + i, rl[i]);
    r.s.cpu7.r[0] = 0x02001100; r.s.cpu7.r[1] = 0x02000900;
    r.put(0x02000000, { 0xEF140000 /*SWI RLUnComp*/, 0xEAFFFFFE });
    r.s.runCycles(2000);
    bool rlOk = true;
    for (int i = 0; i < 8; i++) rlOk &= r.s.bus7.read8(0x02000900 + i) == 'B';
    CHECK(rlOk);
}

void testRealBios() {
    NdsSystem s;
    CHECK(!s.installRealBios(std::vector<uint8_t>(100), std::vector<uint8_t>(16384)));
    CHECK(!s.usingRealBios());

    // A fake ARM7 BIOS whose SWI vector does "MOV r0,#0x77 ; MOVS pc,lr"
    std::vector<uint8_t> b9(4096, 0), b7(16384, 0);
    uint32_t swi[] = {0xE3A00077, 0xE1B0F00E};
    std::memcpy(&b7[8], swi, 8);
    CHECK(s.installRealBios(b9, b7));
    CHECK(s.usingRealBios());
    s.cpu9.halted = true;
    s.cpu7.reset(0x02000000); s.cpu7.setCpsr(0x1F);
    s.bus7.write32(0x02000000, 0xEF000000);   // SWI 0
    s.bus7.write32(0x02000004, 0xE2800001);   // ADD r0,r0,#1
    s.bus7.write32(0x02000008, 0xEAFFFFFE);
    s.runCycles(100);
    CHECK_EQ(s.cpu7.r[0], 0x78);              // real BIOS code ran (no HLE trap), then returned
}

void testHalt() {
    NdsSystem s;
    s.cpu9.halted = true;
    s.cpu7.reset(0x02000000); s.cpu7.setCpsr(0x1F);
    s.bus7.write8(IO + 0x301, 0x80);          // HALTCNT: halt
    CHECK(s.cpu7.halted);
    s.bus7.write32(IO + 0x210, 1);            // IE: VBlank (IME stays 0)
    s.bus7.write16(IO + 0x004, 0x0008);
    s.runCycles(192 * 4260 + 10);
    CHECK(!s.cpu7.halted);                    // woke on IE&IF even though IME=0
}


// Full path through the public API: ROM bytes -> header parse -> direct boot -> HLE BIOS -> IRQs.
// The ARM9 program installs a VBlank handler via the DTCM pointer and counts frames with VBlankIntrWait.
void testEndToEnd() {
    std::vector<uint32_t> a9(0x140 / 4, 0);
    std::vector<uint32_t> main9 = {
        0xE3A00301,            // MOV r0,#0x04000000
        0xE3A01402, 0xE3811C01,// r1 = 0x02000100 (handler)
        0xE3A02402, 0xE382287C, 0xE3822C3F, 0xE38220FC,   // r2 = 0x027C3FFC (DTCM IRQ vector slot)
        0xE5821000,            // STR r1,[r2]
        0xE3A03001, 0xE5803208, 0xE5803210,               // IME=1, IE=VBlank
        0xE3A03008, 0xE1C030B4,                           // DISPSTAT: VBlank IRQ enable
        0xE10F3000, 0xE3C33080, 0xE121F003,               // enable IRQs in CPSR
        0xE3A06402, 0xE3866B02,                           // r6 = 0x02000800 (frame counter)
        0xEF050000,            // loop: SWI VBlankIntrWait
        0xE2855001,            //       ADD r5,r5,#1
        0xE5865000,            //       STR r5,[r6]
        0xEAFFFFFB,            //       B loop (3 instructions back)
    };
    std::copy(main9.begin(), main9.end(), a9.begin());
    const uint32_t handler[] = {
        0xE3A00301, 0xE3A01001, 0xE5801214,               // ack VBlank in IF
        0xE3A02402, 0xE382287C, 0xE3822C3F, 0xE38220F8,   // r2 = 0x027C3FF8 (BIOS IF word)
        0xE5923000, 0xE3833001, 0xE5823000, 0xE12FFF1E,
    };
    std::copy(std::begin(handler), std::end(handler), a9.begin() + 0x100 / 4);

    std::vector<uint8_t> rom(0x1000, 0);
    std::memcpy(&rom[0], "E2ETEST", 7);
    uint32_t hdr9[4] = {0x200, 0x02000000, 0x02000000, (uint32_t)a9.size() * 4};
    uint32_t hdr7[4] = {0x400, 0x02380000, 0x02380000, 4};
    std::memcpy(&rom[0x20], hdr9, 16); std::memcpy(&rom[0x30], hdr7, 16);
    std::memcpy(&rom[0x200], a9.data(), a9.size() * 4);
    uint32_t spin = 0xEAFFFFFE; std::memcpy(&rom[0x400], &spin, 4);

    Emulator emu;
    CHECK(emu.loadRom(rom) == RomError::None);
    CHECK(!emu.usingRealBios());
    for (int i = 0; i < 5; i++) emu.runFrame();
    CHECK_EQ(emu.debugRead32(9, 0x02000800), 5);
    CHECK(emu.debugCpu(9).halted);                 // blocked inside VBlankIntrWait...
    CHECK_EQ(emu.debugCpu(9).cpsr & 0x1F, 0x13);   // ...which runs in SVC mode
    CHECK(emu.debugCpu(7).r[15] == 0x02380000);    // ARM7 spinning in its loop

    // Wrong-sized BIOS is rejected, HLE stays in use
    CHECK(!emu.setBios(std::vector<uint8_t>(10), std::vector<uint8_t>(10)));
}

} // namespace

void runSystemTests() {
    testTimers();
    testLcdTiming();
    testIrqDelivery();
    testVBlankIntrWait();
    testDma();
    testGeometryFifoIrqReasserts();
    testIpc();
    testCartridge();
    testMath();
    testHleSwis();
    testRealBios();
    testHalt();
    testEndToEnd();
}
