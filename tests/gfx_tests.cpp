// 2D engine + VRAM tests: build a scene through the normal register/memory interface, render, check pixels.
#include <algorithm>
#include <cstring>
#include <vector>
#include "check.h"
#include "dsemu/emulator.h"
#include "system.h"

using namespace dsemu;

namespace {

constexpr uint32_t IO = 0x04000000;

uint32_t rgba(uint16_t c) {
    uint32_t r = c & 31, g = (c >> 5) & 31, b = (c >> 10) & 31;
    r = (r << 3) | (r >> 2); g = (g << 3) | (g >> 2); b = (b << 3) | (b >> 2);
    return 0xFF000000u | (b << 16) | (g << 8) | r;
}
uint16_t grey(int k) { return (uint16_t)((k * 2) | ((k * 2) << 5) | ((k * 2) << 10)); }   // distinct per index

struct Gfx {
    NdsSystem s;
    Gfx() {
        s.cpu9.halted = s.cpu7.halted = true;
        s.bus9.write16(IO + 0x304, 0x820F);        // both LCDs/engines on, engine A on top
        pal(0, false, 0, 0x7C00);                  // blue backdrop
    }
    void pal(int eng, bool obj, int idx, uint16_t c) { s.bus9.write16(0x05000000 + eng * 0x400 + (obj ? 0x200 : 0) + idx * 2, c); }
    void greyPalette(int eng, bool obj, int n = 16) { for (int k = 1; k < n; k++) pal(eng, obj, k, grey(k)); }
    void dispcnt(int eng, uint32_t v) { s.bus9.write32(IO + eng * 0x1000, v); }
    void reg16(uint32_t off, uint16_t v) { s.bus9.write16(IO + off, v); }
    void frame() { s.runFrame(); }
    uint32_t px(int eng, int x, int y) { return s.framebuffer(eng)[y * 256 + x]; }
    void vram(uint32_t addr, uint32_t v) { s.bus9.write32(addr, v); }
    void fillTile16(uint32_t base, int tile, uint32_t word) { for (int r = 0; r < 8; r++) vram(base + tile * 32 + r * 4, word); }
    void fillTile256(uint32_t base, int tile, uint8_t idx) { for (int r = 0; r < 16; r++) vram(base + tile * 64 + r * 4, idx * 0x01010101u); }
    void oam(int eng, int i, uint16_t a0, uint16_t a1, uint16_t a2) {
        uint32_t b = 0x07000000 + eng * 0x400 + i * 8;
        s.bus9.write16(b, a0); s.bus9.write16(b + 2, a1); s.bus9.write16(b + 4, a2);
    }
    void hideSprites() { for (int i = 0; i < 128; i++) oam(0, i, 0x200, 0, 0); }
    void bgVramA() { s.bus9.write8(IO + 0x240, 0x81); }     // bank A -> BG engine A
    void objVramA() { s.bus9.write8(IO + 0x241, 0x82); }    // bank B -> OBJ engine A (0x06400000)
};

void testVramMapping() {
    Gfx g;
    auto& b9 = g.s.bus9; auto& b7 = g.s.bus7;
    b9.write8(IO + 0x240, 0x80);                    // A = LCDC
    b9.write32(0x06800000, 0x11223344);
    b9.write8(IO + 0x240, 0x81);                    // A = BG engine A at 0x06000000
    CHECK_EQ(b9.read32(0x06000000), 0x11223344);
    CHECK_EQ(b9.read32(0x06080000), 0x11223344);    // BG region mirrors every 512 KB
    CHECK_EQ(b9.read32(0x06800000), 0);             // no longer visible through LCDC

    b9.write8(IO + 0x241, 0x89);                    // B = BG, offset 1 -> 0x06020000
    b9.write32(0x06020000, 0x55);
    CHECK_EQ(b9.read32(0x06020000), 0x55);
    b9.write8(IO + 0x241, 0x81);                    // B at offset 0: overlaps A, reads are OR-ed
    CHECK_EQ(b9.read32(0x06000000), 0x11223355);    // overlapping banks OR together: A's 0x11223344 | B's 0x55
    b9.write8(IO + 0x241, 0x80);                    // B = LCDC
    CHECK_EQ(b9.read32(0x06820000), 0x55);          // the 0x55 landed in B's first word

    // ARM7 work RAM mapping of banks C and D
    b9.write8(IO + 0x242, 0x80);                    // C = LCDC
    b9.write32(0x06840000, 0xCAFE);
    b9.write8(IO + 0x242, 0x82);                    // C = ARM7 at 0x06000000
    CHECK_EQ(b7.read32(0x06000000), 0xCAFE);
    CHECK_EQ(b7.read8(IO + 0x240) & 1, 1);          // VRAMSTAT
    b7.write32(0x06000004, 0xBEEF);
    b9.write8(IO + 0x242, 0x80);
    CHECK_EQ(b9.read32(0x06840004), 0xBEEF);
    b9.write8(IO + 0x243, 0x8A);                    // D = ARM7 at 0x06020000 (offset 1)
    b7.write32(0x06020000, 0x77);
    CHECK_EQ(b7.read8(IO + 0x240) & 2, 2);
    CHECK_EQ(b7.read32(0x06060000), 0x77);          // ARM7 region mirrors every 256 KB

    // OBJ engine A, bank E and F placement
    b9.write8(IO + 0x241, 0x82);                    // B -> OBJ A
    b9.write32(0x06400000, 0x1234);
    CHECK_EQ(b9.read32(0x06400000), 0x1234);
    b9.write8(IO + 0x245, 0x89);                    // F -> BG A with offset 1: 0x4000
    b9.write32(0x06004000, 0xABCD);
    b9.write8(IO + 0x245, 0x80);                    // F = LCDC
    CHECK_EQ(b9.read32(0x06890000), 0xABCD);

    // Banks H and I mirror when used for the sub engine (desmume "unexpected mirroring", needed by NSMB's world map, whose
    // sub-screen tiles sit at 0x10000 although only H's 32 KB is mapped)
    b9.write8(IO + 0x248, 0x81);                    // H = BG engine B at 0x06200000
    b9.write32(0x06200010, 0xA5A5A5A5);
    CHECK_EQ(b9.read32(0x06210010), 0xA5A5A5A5);    // mirrored at +0x10000
    b9.write8(IO + 0x249, 0x81);                    // I = BG engine B at 0x06208000
    b9.write32(0x06208020, 0x5A5A5A5A);
    CHECK_EQ(b9.read32(0x0620C020), 0x5A5A5A5A);    // +0x4000
    CHECK_EQ(b9.read32(0x06218020), 0x5A5A5A5A);    // +0x10000
    b9.write8(IO + 0x249, 0x82);                    // I = OBJ engine B
    b9.write32(0x06600040, 0x12345678);
    CHECK_EQ(b9.read32(0x06604040), 0x12345678);    // wraps into the next 16 KB page

    // 8-bit writes are ignored for palette and OAM, allowed for VRAM
    b9.write16(0x05000010, 0x1234);
    b9.write8(0x05000010, 0xFF);
    CHECK_EQ(b9.read16(0x05000010), 0x1234);
    b9.write8(IO + 0x240, 0x81);
    b9.write8(0x06000100, 0x5A);
    CHECK_EQ(b9.read8(0x06000100), 0x5A);
}

void testBlankAndVramDisplay() {
    Gfx g;
    g.dispcnt(0, 0x80);                             // forced blank
    g.frame();
    CHECK_EQ(g.px(0, 10, 10), 0xFFFFFFFFu);

    g.dispcnt(0, 0x00000000);                       // display mode 0 = off (white)
    g.frame();
    CHECK_EQ(g.px(0, 10, 10), 0xFFFFFFFFu);

    g.s.bus9.write8(IO + 0x240, 0x80);              // bank A as LCDC
    g.s.bus9.write16(0x06800000 + 3 * 512 + 10, 0x001F);   // pixel (5,3) = red
    g.s.bus9.write16(0x06800000 + 3 * 512 + 12, 0x03E0);   // pixel (6,3) = green
    g.dispcnt(0, 2u << 16);                         // VRAM display from bank A
    g.frame();
    CHECK_EQ(g.px(0, 5, 3), 0xFF0000FFu);
    CHECK_EQ(g.px(0, 6, 3), 0xFF00FF00u);
    CHECK_EQ(g.px(0, 7, 3), 0xFF000000u);           // unset pixel: black

    // Unpowered engine shows black; swap bit moves engine A to the bottom screen
    g.s.bus9.write16(IO + 0x304, 0x0005);
    g.frame();
    CHECK_EQ(g.px(0, 5, 3), 0xFF000000u);
    CHECK_EQ(g.s.topEngine(), 1);
    g.s.bus9.write16(IO + 0x304, 0x820F);
    CHECK_EQ(g.s.topEngine(), 0);

    // Master brightness: full white and full black
    g.dispcnt(0, 2u << 16);
    g.reg16(0x6C, (1 << 14) | 16);
    g.frame();
    CHECK_EQ(g.px(0, 7, 3), 0xFFFFFFFFu);
    g.reg16(0x6C, (2 << 14) | 16);
    g.frame();
    CHECK_EQ(g.px(0, 5, 3), 0xFF000000u);
}

void testTextBackgrounds() {
    // 16-color tile, flips, palette bank, scrolling
    {
        Gfx g; g.bgVramA(); g.greyPalette(0, false, 32);
        g.dispcnt(0, 0x10100);                      // graphics, BG0
        g.reg16(0x08, 1 << 8);                      // BG0CNT: screen base 1 (0x800)
        g.fillTile16(0x06000000, 1, 0x87654321);    // columns hold indices 1..8
        g.vram(0x06000800, 1);                      // map (0,0) = tile 1
        g.frame();
        for (int x = 0; x < 8; x++) CHECK_EQ(g.px(0, x, 0), rgba(grey(x + 1)));
        CHECK_EQ(g.px(0, 8, 0), rgba(0x7C00));      // tile 0 is transparent: backdrop

        g.vram(0x06000800, 1 | 0x400);              // H flip
        g.frame();
        CHECK_EQ(g.px(0, 0, 0), rgba(grey(8)));
        CHECK_EQ(g.px(0, 7, 0), rgba(grey(1)));

        g.vram(0x06000800, 1 | (2 << 12));          // palette bank 2 (index 32+)
        g.pal(0, false, 33, 0x03E0);
        g.frame();
        CHECK_EQ(g.px(0, 0, 0), 0xFF00FF00u);

        g.vram(0x06000800, 1);
        g.reg16(0x10, 3);                           // BG0HOFS = 3
        g.frame();
        CHECK_EQ(g.px(0, 0, 0), rgba(grey(4)));
        CHECK_EQ(g.px(0, 4, 0), rgba(grey(8)));
    }
    // V flip with a tile whose rows differ
    {
        Gfx g; g.bgVramA(); g.greyPalette(0, false);
        g.dispcnt(0, 0x10100); g.reg16(0x08, 1 << 8);
        for (int r = 0; r < 8; r++) g.vram(0x06000000 + 2 * 32 + r * 4, (r + 1) * 0x11111111u);
        g.vram(0x06000800, 2);
        g.frame();
        CHECK_EQ(g.px(0, 0, 0), rgba(grey(1)));
        CHECK_EQ(g.px(0, 0, 7), rgba(grey(8)));
        g.vram(0x06000800, 2 | 0x800);
        g.frame();
        CHECK_EQ(g.px(0, 0, 0), rgba(grey(8)));
        CHECK_EQ(g.px(0, 0, 7), rgba(grey(1)));
    }
    // 256-color tile
    {
        Gfx g; g.bgVramA(); g.pal(0, false, 10, 0x03E0);
        g.dispcnt(0, 0x10100); g.reg16(0x08, (1 << 8) | 0x80);
        g.fillTile256(0x06000000, 1, 10);
        g.vram(0x06000800, 1);
        g.frame();
        CHECK_EQ(g.px(0, 3, 3), 0xFF00FF00u);
        CHECK_EQ(g.px(0, 8, 3), rgba(0x7C00));
    }
    // 512x256 map: second screen block shows up past x=256
    {
        Gfx g; g.bgVramA(); g.greyPalette(0, false);
        g.dispcnt(0, 0x10100); g.reg16(0x08, (1 << 8) | (1 << 14));
        g.fillTile16(0x06000000, 1, 0x87654321);
        g.vram(0x06001000, 1);                      // block 2, entry (0,0)
        g.reg16(0x10, 252);                         // HOFS
        g.frame();
        CHECK_EQ(g.px(0, 4, 0), rgba(grey(1)));
        CHECK_EQ(g.px(0, 11, 0), rgba(grey(8)));
        CHECK_EQ(g.px(0, 0, 0), rgba(0x7C00));
    }
    // Vertical scroll and 256x512
    {
        Gfx g; g.bgVramA(); g.greyPalette(0, false);
        g.dispcnt(0, 0x10100); g.reg16(0x08, (1 << 8) | (2 << 14));
        g.fillTile16(0x06000000, 1, 0x87654321);
        g.vram(0x06001000, 1);                      // lower block, entry (0,0): sy = 256
        g.reg16(0x12, 250);                         // VOFS
        g.frame();
        CHECK_EQ(g.px(0, 0, 6), rgba(grey(1)));     // y=6 -> sy=256
        CHECK_EQ(g.px(0, 0, 5), rgba(0x7C00));
    }
    // Mosaic (horizontal 4x)
    {
        Gfx g; g.bgVramA(); g.greyPalette(0, false);
        g.dispcnt(0, 0x10100); g.reg16(0x08, (1 << 8) | 0x40);
        g.fillTile16(0x06000000, 1, 0x87654321);
        g.vram(0x06000800, 1);
        g.reg16(0x4C, 3);                           // BG mosaic H = 4
        g.frame();
        CHECK_EQ(g.px(0, 3, 0), rgba(grey(1)));
        CHECK_EQ(g.px(0, 4, 0), rgba(grey(5)));
        CHECK_EQ(g.px(0, 7, 0), rgba(grey(5)));
    }
}

void testSprites() {
    // basic placement, clipping to the sprite box
    {
        Gfx g; g.objVramA(); g.pal(0, true, 1, 0x001F);
        g.s.bus9.write8(IO + 0x240, 0x81);          // (BG VRAM present but BG disabled)
        g.dispcnt(0, 0x10000 | 0x1000 | 0x10);      // graphics, OBJ on, 1D mapping
        g.hideSprites();
        for (int r = 0; r < 8; r++) g.vram(0x06400000 + r * 4, 0x11111111);
        g.oam(0, 0, 10, 20, 0);                     // Y=10, X=20, 8x8
        g.frame();
        CHECK_EQ(g.px(0, 20, 10), 0xFF0000FFu);
        CHECK_EQ(g.px(0, 27, 17), 0xFF0000FFu);
        CHECK_EQ(g.px(0, 19, 10), rgba(0x7C00));
        CHECK_EQ(g.px(0, 28, 10), rgba(0x7C00));
        CHECK_EQ(g.px(0, 20, 9), rgba(0x7C00));
        CHECK_EQ(g.px(0, 20, 18), rgba(0x7C00));

        g.oam(0, 0, 250, 20, 0);                    // Y wraps around the top of the screen
        g.frame();
        CHECK_EQ(g.px(0, 20, 0), 0xFF0000FFu);
        CHECK_EQ(g.px(0, 20, 1), 0xFF0000FFu);
        CHECK_EQ(g.px(0, 20, 2), rgba(0x7C00));

        g.oam(0, 0, 10, 0x1F0, 0);                  // X = 496 -> -16: fully off the left edge (8 wide)
        g.frame();
        CHECK_EQ(g.px(0, 0, 10), rgba(0x7C00));
        g.oam(0, 0, 10, 0x1FC, 0);                  // X = -4: right half visible
        g.frame();
        CHECK_EQ(g.px(0, 3, 10), 0xFF0000FFu);
        CHECK_EQ(g.px(0, 4, 10), rgba(0x7C00));
    }
    // horizontal flip
    {
        Gfx g; g.objVramA(); g.greyPalette(0, true);
        g.dispcnt(0, 0x10000 | 0x1000 | 0x10); g.hideSprites();
        for (int r = 0; r < 8; r++) g.vram(0x06400000 + r * 4, 0x87654321);
        g.oam(0, 0, 10, 20 | 0x1000, 0);
        g.frame();
        CHECK_EQ(g.px(0, 20, 10), rgba(grey(8)));
        CHECK_EQ(g.px(0, 27, 10), rgba(grey(1)));
    }
    // 2D vs 1D tile mapping of a 16x16 sprite
    {
        Gfx g; g.objVramA(); g.greyPalette(0, true);
        g.dispcnt(0, 0x10000 | 0x1000);             // 2D mapping
        g.hideSprites();
        const int tiles2D[4] = {0, 1, 32, 33};
        for (int q = 0; q < 4; q++) for (int r = 0; r < 8; r++) g.vram(0x06400000 + tiles2D[q] * 32 + r * 4, (q + 1) * 0x11111111u);
        g.oam(0, 0, 10, 20 | (1 << 14), 0);
        g.frame();
        CHECK_EQ(g.px(0, 20, 10), rgba(grey(1)));
        CHECK_EQ(g.px(0, 28, 10), rgba(grey(2)));
        CHECK_EQ(g.px(0, 20, 18), rgba(grey(3)));
        CHECK_EQ(g.px(0, 28, 18), rgba(grey(4)));

        g.dispcnt(0, 0x10000 | 0x1000 | 0x10);      // 1D mapping: tiles 0,1,2,3 in order
        for (int q = 0; q < 4; q++) for (int r = 0; r < 8; r++) g.vram(0x06400000 + q * 32 + r * 4, (q + 1) * 0x11111111u);
        g.frame();
        CHECK_EQ(g.px(0, 28, 10), rgba(grey(2)));
        CHECK_EQ(g.px(0, 20, 18), rgba(grey(3)));
        CHECK_EQ(g.px(0, 28, 18), rgba(grey(4)));
    }
    // priority against a background
    {
        Gfx g; g.objVramA(); g.bgVramA(); g.pal(0, true, 1, 0x001F); g.pal(0, false, 1, 0x03E0);
        g.dispcnt(0, 0x10000 | 0x1000 | 0x100 | 0x10); g.hideSprites();
        for (int r = 0; r < 8; r++) { g.vram(0x06400000 + r * 4, 0x11111111); g.vram(0x06000000 + r * 4, 0x11111111); }
        g.reg16(0x08, (4 << 8));                    // BG0: priority 0, screen base 4 (all tile 0 = solid green)
        g.oam(0, 0, 10, 20, 1 << 10);               // sprite priority 1
        g.frame();
        CHECK_EQ(g.px(0, 22, 12), 0xFF00FF00u);     // BG wins
        g.oam(0, 0, 10, 20, 0);                     // sprite priority 0 ties with BG0: sprite wins
        g.frame();
        CHECK_EQ(g.px(0, 22, 12), 0xFF0000FFu);
        CHECK_EQ(g.px(0, 40, 12), 0xFF00FF00u);
    }
    // rotation/scaling with double-size bounding box
    {
        Gfx g; g.objVramA(); g.pal(0, true, 1, 0x001F);
        g.dispcnt(0, 0x10000 | 0x1000 | 0x10); g.hideSprites();
        for (int r = 0; r < 8; r++) g.vram(0x06400000 + r * 4, 0x11111111);
        g.s.bus9.write16(0x07000006, 0x80);         // group 0: PA = 0.5
        g.s.bus9.write16(0x0700000E, 0);            // PB
        g.s.bus9.write16(0x07000016, 0);            // PC
        g.s.bus9.write16(0x0700001E, 0x80);         // PD = 0.5
        g.oam(0, 0, 10 | 0x100 | 0x200, 20, 0);     // rot/scale + double size: 16x16 box
        g.frame();
        CHECK_EQ(g.px(0, 20, 10), 0xFF0000FFu);
        CHECK_EQ(g.px(0, 35, 25), 0xFF0000FFu);     // far corner is covered: the 8x8 sprite is magnified 2x
        CHECK_EQ(g.px(0, 36, 10), rgba(0x7C00));
    }
    // semi-transparent sprite blends with the BG below
    {
        Gfx g; g.objVramA(); g.bgVramA(); g.pal(0, true, 1, 0x001F); g.pal(0, false, 1, 0x03E0);
        g.dispcnt(0, 0x10000 | 0x1000 | 0x100 | 0x10); g.hideSprites();
        for (int r = 0; r < 8; r++) { g.vram(0x06400000 + r * 4, 0x11111111); g.vram(0x06000000 + r * 4, 0x11111111); }
        g.reg16(0x08, (4 << 8) | 1);                // BG0 priority 1
        g.reg16(0x52, 0x0808);                      // EVA = EVB = 8
        g.reg16(0x50, 0x0100);                      // second target: BG0
        g.oam(0, 0, 10 | (1 << 10), 20, 0);         // OBJ mode 1: semi-transparent
        g.frame();
        uint16_t expect = (uint16_t)(((0x1F * 8 + 0) >> 4) | ((((0 * 8) + (0x1F * 8)) >> 4) << 5));   // r=15, g=15
        CHECK_EQ(g.px(0, 22, 12), rgba(expect));
    }
}

void testWindowsAndEffects() {
    auto scene = [](Gfx& g) {
        g.bgVramA(); g.pal(0, false, 1, 0x001F); g.pal(0, false, 2, 0x03E0);
        g.fillTile16(0x06000000, 0, 0x11111111);    // BG0 tile 0: solid index 1 (red)
        g.fillTile16(0x06004000, 0, 0x22222222);    // BG1 tile 0 at char base 1: solid index 2 (green)
        g.reg16(0x08, (4 << 8) | 0);                // BG0: screen base 4, char base 0, prio 0
        g.reg16(0x0A, (5 << 8) | (1 << 2) | 1);     // BG1: screen base 5, char base 1, prio 1
        g.dispcnt(0, 0x10000 | 0x100 | 0x200);      // BG0 + BG1
    };
    {   // no window: BG0 (priority 0) covers BG1
        Gfx g; scene(g); g.frame();
        CHECK_EQ(g.px(0, 15, 25), 0xFF0000FFu);
    }
    {   // window 0 shows only BG1 inside; outside shows only BG0
        Gfx g; scene(g);
        g.dispcnt(0, 0x10000 | 0x100 | 0x200 | 0x2000);
        g.reg16(0x40, (10 << 8) | 20);              // WIN0H: x 10..19
        g.reg16(0x44, (0 << 8) | 50);               // WIN0V: y 0..49
        g.reg16(0x48, 0x0002);                      // WININ: BG1 only
        g.reg16(0x4A, 0x0001);                      // WINOUT: BG0 only
        g.frame();
        CHECK_EQ(g.px(0, 15, 25), 0xFF00FF00u);
        CHECK_EQ(g.px(0, 5, 25), 0xFF0000FFu);
        CHECK_EQ(g.px(0, 20, 25), 0xFF0000FFu);     // right edge is exclusive
        CHECK_EQ(g.px(0, 15, 60), 0xFF0000FFu);
    }
    {   // brighten BG0 (first target)
        Gfx g; scene(g);
        g.reg16(0x50, (2 << 6) | 1); g.reg16(0x54, 8);
        g.frame();
        CHECK_EQ(g.px(0, 3, 3), rgba(0x001F | (15 << 5) | (15 << 10)));  // r stays 31, g,b = 0 + 31*8/16 = 15
    }
    {   // darken
        Gfx g; scene(g);
        g.reg16(0x50, (3 << 6) | 1); g.reg16(0x54, 16);
        g.frame();
        CHECK_EQ(g.px(0, 3, 3), rgba(0));
    }
    {   // alpha blend BG0 over BG1
        Gfx g; scene(g);
        g.reg16(0x50, (1 << 6) | 1 | (1 << 9)); g.reg16(0x52, 0x0808);
        g.frame();
        CHECK_EQ(g.px(0, 3, 3), rgba(15 | (15 << 5)));
    }
    {   // effects disabled by the window's effect bit
        Gfx g; scene(g);
        g.dispcnt(0, 0x10000 | 0x100 | 0x200 | 0x2000);
        g.reg16(0x40, (0 << 8) | 0xFF); g.reg16(0x44, 192);
        g.reg16(0x48, 0x001F);                      // layers on, effect bit (0x20) off
        g.reg16(0x4A, 0x003F);
        g.reg16(0x50, (3 << 6) | 1); g.reg16(0x54, 16);
        g.frame();
        CHECK_EQ(g.px(0, 3, 3), 0xFF0000FFu);
    }
}

void testAffineAndBitmapBackgrounds() {
    {   // affine BG2 (mode 2): identity, scale, wrap, reference point
        Gfx g; g.bgVramA(); g.greyPalette(0, false);
        g.fillTile256(0x06000000, 1, 3);
        g.vram(0x06000800, 1);                      // map byte 0 = tile 1 (screen base 1)
        g.dispcnt(0, 0x10000 | 2 | 0x400);          // BG mode 2, BG2 on
        g.reg16(0x0C, (1 << 8));                    // BG2CNT: 128x128, screen base 1
        g.reg16(0x20, 0x100); g.reg16(0x26, 0x100); // PA = PD = 1.0
        g.frame();
        CHECK_EQ(g.px(0, 0, 0), rgba(grey(3)));
        CHECK_EQ(g.px(0, 7, 7), rgba(grey(3)));
        CHECK_EQ(g.px(0, 8, 0), rgba(0x7C00));      // map byte 1 = tile 0 (transparent)
        CHECK_EQ(g.px(0, 130, 0), rgba(0x7C00));    // outside 128x128, no wrap

        g.reg16(0x20, 0x200);                       // PA = 2.0: x=4 -> texel 8
        g.frame();
        CHECK_EQ(g.px(0, 3, 0), rgba(grey(3)));
        CHECK_EQ(g.px(0, 4, 0), rgba(0x7C00));

        g.reg16(0x20, 0x100);
        g.reg16(0x0C, (1 << 8) | 0x2000);           // wrap
        g.frame();
        CHECK_EQ(g.px(0, 128, 0), rgba(grey(3)));   // texel 0 again

        g.reg16(0x0C, (1 << 8));
        g.s.bus9.write32(IO + 0x28, 8 << 8);        // BG2X = 8: screen x=0 starts at texel 8
        g.frame();
        CHECK_EQ(g.px(0, 0, 0), rgba(0x7C00));
    }
    {   // extended direct-color bitmap on BG2 (mode 5)
        Gfx g; g.bgVramA();
        g.dispcnt(0, 0x10000 | 5 | 0x400);
        g.reg16(0x0C, (1 << 14) | 0x84);            // 256x256, bitmap, direct color
        g.reg16(0x20, 0x100); g.reg16(0x26, 0x100);
        g.s.bus9.write16(0x06000000 + (2 * 256 + 5) * 2, 0x8000 | 0x001F);   // texel (5,2): opaque red
        g.s.bus9.write16(0x06000000 + (2 * 256 + 6) * 2, 0x03E0);           // alpha bit clear: transparent
        g.frame();
        CHECK_EQ(g.px(0, 5, 2), 0xFF0000FFu);
        CHECK_EQ(g.px(0, 6, 2), rgba(0x7C00));
    }
    {   // extended 256-color bitmap
        Gfx g; g.bgVramA(); g.pal(0, false, 9, 0x03E0);
        g.dispcnt(0, 0x10000 | 5 | 0x400);
        g.reg16(0x0C, (1 << 14) | 0x80);
        g.reg16(0x20, 0x100); g.reg16(0x26, 0x100);
        g.s.bus9.write8(0x06000000 + 3 * 256 + 4, 9);
        g.frame();
        CHECK_EQ(g.px(0, 4, 3), 0xFF00FF00u);
    }
    {   // extended tilemap with flips (16-bit map entries)
        Gfx g; g.bgVramA(); g.greyPalette(0, false);
        for (int r = 0; r < 8; r++) { g.vram(0x06000000 + 64 + r * 8, 0x04030201); g.vram(0x06000000 + 64 + r * 8 + 4, 0x08070605); }   // tile 1: columns 1..8
        g.vram(0x06000800, 1 | 0x400);              // entry (0,0): tile 1, H flip
        g.dispcnt(0, 0x10000 | 3 | 0x800);          // mode 3: BG3 is extended
        g.reg16(0x0E, (1 << 8));                    // BG3CNT: 128x128 tilemap, screen base 1
        g.reg16(0x30, 0x100); g.reg16(0x36, 0x100);
        g.frame();
        CHECK_EQ(g.px(0, 0, 0), rgba(grey(8)));
        CHECK_EQ(g.px(0, 7, 0), rgba(grey(1)));
    }
}

void testEngineBAndOutput() {
    Gfx g;
    g.s.bus9.write8(IO + 0x242, 0x84);              // bank C -> BG engine B at 0x06200000
    g.pal(1, false, 1, 0x03E0);
    g.fillTile16(0x06200000, 0, 0x11111111);
    g.s.bus9.write16(IO + 0x1008, 4 << 8);          // BG0CNT_B: screen base 4
    g.dispcnt(1, 0x10000 | 0x100);
    g.frame();
    CHECK_EQ(g.px(1, 0, 0), 0xFF00FF00u);
    CHECK_EQ(g.px(1, 255, 191), 0xFF00FF00u);

    // Emulator API: swap bit picks the top screen
    g.s.bus9.write16(IO + 0x304, 0x020F);           // swap = 0: engine B on top
    CHECK_EQ(g.s.topEngine(), 1);
}

// Whole path: ROM -> CPU code sets VRAM bank + display registers and fills VRAM -> pixels appear.
void testCpuDrivenDisplay() {
    std::vector<uint32_t> code = {
        0xE3A00301,            // MOV r0,#0x04000000
        0xE3A01080,            // MOV r1,#0x80
        0xE5C01240,            // STRB r1,[r0,#0x240]   VRAMCNT_A = enabled, LCDC
        0xE3A01802,            // MOV r1,#0x20000
        0xE5801000,            // STR r1,[r0]           DISPCNT: display mode 2 (VRAM display, bank A)
        0xE3A02668,            // MOV r2,#0x06800000
        0xE3A0301F,            // MOV r3,#0x1F          red
        0xE3A04903,            // MOV r4,#0xC000        256*192 pixels
        0xE0C230B2,            // loop: STRH r3,[r2],#2
        0xE2544001,            //       SUBS r4,r4,#1
        0x1AFFFFFC,            //       BNE loop
        0xEAFFFFFE,            // B .
    };
    std::vector<uint8_t> rom(0x1000, 0);
    std::memcpy(&rom[0], "GFXTEST", 7);
    uint32_t h9[4] = {0x200, 0x02000000, 0x02000000, (uint32_t)code.size() * 4};
    uint32_t h7[4] = {0x400, 0x02380000, 0x02380000, 4};
    std::memcpy(&rom[0x20], h9, 16); std::memcpy(&rom[0x30], h7, 16);
    std::memcpy(&rom[0x200], code.data(), code.size() * 4);
    uint32_t spin = 0xEAFFFFFE; std::memcpy(&rom[0x400], &spin, 4);

    Emulator emu;
    CHECK(emu.loadRom(rom) == RomError::None);
    emu.runFrame(); emu.runFrame();
    const uint32_t* top = emu.framebuffer(Screen::Top);
    CHECK_EQ(top[0], 0xFF0000FFu);
    CHECK_EQ(top[191 * 256 + 255], 0xFF0000FFu);
    CHECK_EQ(emu.framebuffer(Screen::Bottom)[0], 0xFFFFFFFFu);   // engine B: display mode 0 = white
}


void testDisplayCapture() {
    {   // capture the engine's output (solid red BG) into bank C and read it back
        Gfx g; g.bgVramA(); g.pal(0, false, 1, 0x001F);
        g.fillTile16(0x06000000, 0, 0x11111111);
        g.reg16(0x08, 4 << 8);
        g.dispcnt(0, 0x10000 | 0x100);
        g.s.bus9.write8(IO + 0x242, 0x80);                        // bank C as LCDC so we can read it
        g.s.bus9.write32(IO + 0x64, 0x80000000u | (2u << 16) | (3u << 20) | 16);   // enable, source A, block C, 256x192, EVA=16
        g.frame(); g.frame();
        CHECK_EQ(g.s.bus9.read16(0x06840000), 0x801F);            // first pixel: red with the alpha bit
        CHECK_EQ(g.s.bus9.read16(0x06840000 + 191 * 512 + 510), 0x801F);   // last pixel of the last line
        CHECK_EQ(g.s.bus9.read32(IO + 0x64) >> 31, 0);            // the enable bit cleared itself
    }
    {   // blend the engine output with a VRAM bitmap (source B), 50/50
        Gfx g; g.bgVramA(); g.pal(0, false, 1, 0x001F);
        g.fillTile16(0x06000000, 0, 0x11111111);
        g.reg16(0x08, 4 << 8);
        g.dispcnt(0, 0x10000 | 0x100 | (3u << 18));                // graphics mode; VRAM block D is capture source B
        g.s.bus9.write8(IO + 0x243, 0x80);                        // bank D as LCDC
        for (int i = 0; i < 256 * 192; i += 2) g.s.bus9.write32(0x06860000 + i * 2, 0x83E083E0u);   // green
        g.s.bus9.write8(IO + 0x242, 0x80);
        g.s.bus9.write32(IO + 0x64, 0x80000000u | (2u << 16) | (3u << 20) | (2u << 29) | 8 | (8 << 8));
        g.frame(); g.frame();
        CHECK_EQ(g.s.bus9.read16(0x06840000), 0x8000 | 15 | (15 << 5));
    }
    {   // the captured frame can be displayed through VRAM display mode (the usual motion-blur / transition trick)
        Gfx g; g.bgVramA(); g.pal(0, false, 1, 0x03E0);
        g.fillTile16(0x06000000, 0, 0x11111111);
        g.reg16(0x08, 4 << 8);
        g.dispcnt(0, 0x10000 | 0x100);
        g.s.bus9.write32(IO + 0x64, 0x80000000u | (3u << 16) | (3u << 20) | 16);   // capture into bank D
        g.frame(); g.frame();
        g.dispcnt(0, (2u << 16) | (3u << 18));                    // now show bank D directly
        g.frame();
        CHECK_EQ(g.px(0, 100, 100), 0xFF00FF00u);
    }
    {   // Regression (Pokemon Black 2 title): capture source A is the rendered graphics screen even while VRAM display
        // mode shows the bank being captured into. Capturing what is displayed would just re-capture stale VRAM.
        Gfx g; g.bgVramA(); g.pal(0, false, 1, 0x001F);
        g.fillTile16(0x06000000, 0, 0x11111111);
        g.reg16(0x08, 4 << 8);
        g.s.bus9.write8(IO + 0x243, 0x80);                        // bank D as LCDC
        for (int i = 0; i < 256 * 192; i += 2) g.s.bus9.write32(0x06860000 + i * 2, 0x83E083E0u);   // stale green frame
        g.dispcnt(0, (2u << 16) | (3u << 18) | 0x100);            // show bank D, BG0 still renders (red)
        g.s.bus9.write32(IO + 0x64, 0x80000000u | (3u << 16) | (3u << 20) | 16);   // capture graphics into bank D
        g.frame(); g.frame();
        CHECK_EQ(g.s.bus9.read16(0x06860000), 0x801F);            // the new red frame, not the old green one
        CHECK_EQ(g.s.bus9.read16(0x06860000 + 191 * 512 + 510), 0x801F);
    }
}

} // namespace

void runGfxTests() {
    testVramMapping();
    testBlankAndVramDisplay();
    testTextBackgrounds();
    testSprites();
    testWindowsAndEffects();
    testAffineAndBitmapBackgrounds();
    testEngineBAndOutput();
    testCpuDrivenDisplay();
    testDisplayCapture();
}
