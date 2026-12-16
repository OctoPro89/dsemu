// 3D engine tests: geometry commands in, pixels out (through the 2D engine's BG0 3D layer).
#include <cmath>
#include <cstring>
#include <initializer_list>
#include <vector>
#include "check.h"
#include "system.h"

using namespace dsemu;

namespace {

constexpr uint32_t IO = 0x04000000;

inline uint32_t pack16(int lo, int hi) { return (uint32_t)(lo & 0xFFFF) | ((uint32_t)(hi & 0xFFFF) << 16); }

struct G3 {
    NdsSystem s;
    G3() {
        s.cpu9.halted = s.cpu7.halted = true;
        s.bus9.write16(IO + 0x304, 0x820F);
        s.bus9.write16(0x05000000, 0x7C00);              // 2D backdrop: blue
        s.bus9.write32(IO, (1u << 16) | 0x100 | 0x08);   // graphics mode, BG0 shows the 3D layer
        s.bus9.write32(IO + 0x60, 0);
        s.bus9.write16(IO + 0x350, 0);                   // clear color: transparent
        s.bus9.write32(IO + 0x354, 0x7FFF);              // clear depth: farthest (games always set this)
    }
    // One command per FIFO word, followed by its parameter words
    void cmd(int op, std::initializer_list<uint32_t> params = {}) {
        s.bus9.write32(IO + 0x400, (uint32_t)op);
        for (uint32_t p : params) s.bus9.write32(IO + 0x400, p);
    }
    void vtx(int x, int y, int z = 0) { cmd(0x23, {pack16(x, y), (uint32_t)(z & 0xFFFF)}); }
    void tri(uint32_t attr, uint32_t color, int x0, int y0, int x1, int y1, int x2, int y2, int z = 0) {
        cmd(0x29, {attr}); cmd(0x20, {color}); cmd(0x40, {0});
        vtx(x0, y0, z); vtx(x1, y1, z); vtx(x2, y2, z);
        cmd(0x41);
    }
    void show() { cmd(0x50, {0}); s.runFrame(); s.runFrame(); }   // swap, render at VBlank, then display
    uint32_t px(int x, int y) { return s.framebuffer(0)[y * 256 + x]; }
};

const uint32_t kFront = 0x001F0080;    // opaque, render front faces, modulation
const uint32_t kBack = 0x001F0040;

void testMatrices() {
    G3 g;
    g.cmd(0x10, {1});                                          // MTX_MODE = position
    g.cmd(0x1C, {0x1000, 0x2000, 0x3000});                     // MTX_TRANS
    CHECK_EQ(g.s.bus9.read32(IO + 0x640 + 12 * 4), 0x1000);    // CLIPMTX_RESULT: translation row
    CHECK_EQ(g.s.bus9.read32(IO + 0x640 + 13 * 4), 0x2000);
    CHECK_EQ(g.s.bus9.read32(IO + 0x640 + 14 * 4), 0x3000);
    CHECK_EQ(g.s.bus9.read32(IO + 0x640 + 0), 0x1000);         // diagonal stays 1.0
    g.cmd(0x1B, {0x2000, 0x2000, 0x2000});                     // MTX_SCALE x2: (T then S): translation is scaled? no: S applied before T
    CHECK_EQ(g.s.bus9.read32(IO + 0x640 + 0), 0x2000);
    g.cmd(0x15);                                               // identity
    CHECK_EQ(g.s.bus9.read32(IO + 0x640 + 12 * 4), 0);
    // push / pop / store / restore
    g.cmd(0x1C, {0x1000, 0, 0});
    g.cmd(0x11);                                               // push
    g.cmd(0x1C, {0x1000, 0, 0});
    CHECK_EQ(g.s.bus9.read32(IO + 0x640 + 12 * 4), 0x2000);
    g.cmd(0x12, {1});                                          // pop 1
    CHECK_EQ(g.s.bus9.read32(IO + 0x640 + 12 * 4), 0x1000);
    g.cmd(0x13, {5});                                          // store at 5
    g.cmd(0x15);
    g.cmd(0x14, {5});                                          // restore from 5
    CHECK_EQ(g.s.bus9.read32(IO + 0x640 + 12 * 4), 0x1000);
    CHECK_EQ((g.s.bus9.read32(IO + 0x600) >> 8) & 31, 0);      // stack pointer back at 0
    // direct command registers: MTX_TRANS lives at 0x04000470 and takes three words
    g.cmd(0x15);
    g.s.bus9.write32(IO + 0x470, 0x4000); g.s.bus9.write32(IO + 0x470, 0); g.s.bus9.write32(IO + 0x470, 0);
    CHECK_EQ(g.s.bus9.read32(IO + 0x640 + 12 * 4), 0x4000);
    // packed commands: one word carrying MTX_MODE and MTX_IDENTITY (+1 parameter for the mode)
    g.s.bus9.write32(IO + 0x400, 0x15 << 8 | 0x10);            // MTX_MODE then MTX_IDENTITY
    g.s.bus9.write32(IO + 0x400, 0);                           // parameter of MTX_MODE (projection)
    g.cmd(0x1C, {0x800, 0, 0});
    g.cmd(0x10, {1});
    CHECK_EQ(g.s.bus9.read32(IO + 0x640 + 12 * 4), 0x4000 + 0x800);   // clip = pos * proj: projection now translated
}

void testTriangleAndCulling() {
    G3 g;
    g.tri(kFront, 0x001F, -2048, -2048, 2048, -2048, 0, 2048);        // CCW red triangle
    g.show();
    CHECK_EQ(g.px(128, 96), 0xFF0000FFu);
        CHECK_EQ(g.px(5, 5), 0xFFFF0000u);

    G3 cw;   // clockwise winding with "front only" is culled; with back faces enabled it shows
    cw.tri(kFront, 0x001F, -2048, -2048, 0, 2048, 2048, -2048);
    cw.show();
    CHECK_EQ(cw.px(128, 96), 0xFFFF0000u);
    G3 cw2;
    cw2.tri(kFront | 0x40, 0x001F, -2048, -2048, 0, 2048, 2048, -2048);
    cw2.show();
    CHECK_EQ(cw2.px(128, 96), 0xFF0000FFu);
    G3 back;
    back.tri(kBack, 0x001F, -2048, -2048, 0, 2048, 2048, -2048);      // back-face-only polygon, drawn when CW
    back.show();
    CHECK_EQ(back.px(128, 96), 0xFF0000FFu);

    // the triangle's footprint: apex near the top, base at the bottom
    CHECK_EQ(g.px(128, 60), 0xFF0000FFu);
    CHECK_EQ(g.px(30, 140), 0xFFFF0000u);
    // clear color with alpha shows through the 2D layers
    G3 c;
    c.s.bus9.write32(IO + 0x350, 0x001F0000 | 0x03E0);                // opaque green clear color
    c.show();
    CHECK_EQ(c.px(10, 10), 0xFF00FF00u);
}

void testDepthAndInterpolation() {
    {   // near red vs far green, both draw orders
        for (int order = 0; order < 2; order++) {
            G3 g;
            if (order == 0) { g.tri(kFront, 0x001F, -2048, -2048, 2048, -2048, 0, 2048, -0x400); g.tri(kFront, 0x03E0, -2048, -2048, 2048, -2048, 0, 2048, 0x400); }
            else            { g.tri(kFront, 0x03E0, -2048, -2048, 2048, -2048, 0, 2048, 0x400); g.tri(kFront, 0x001F, -2048, -2048, 2048, -2048, 0, 2048, -0x400); }
            g.show();
            CHECK_EQ(g.px(128, 96), 0xFF0000FFu);   // the nearer (z=-0x400) red triangle wins either way
        }
    }
    {   // Gouraud shading across a triangle
        G3 g;
        g.cmd(0x29, {kFront}); g.cmd(0x40, {0});
        g.cmd(0x20, {0x001F}); g.vtx(-4096, -4096);
        g.cmd(0x20, {0x03E0}); g.vtx(4096, -4096);
        g.cmd(0x20, {0x7C00}); g.vtx(0, 4096);
        g.cmd(0x41); g.show();
        uint32_t nearRed = g.px(4, 187), mid = g.px(128, 120);
        CHECK((nearRed & 0xFF) > 0xD0 && ((nearRed >> 8) & 0xFF) < 0x30);        // strongly red at the red corner
        int r = mid & 0xFF, gg = (mid >> 8) & 0xFF, b = (mid >> 16) & 0xFF;
        CHECK(r > 40 && gg > 40 && b > 20);                                     // a blend of all three in the middle
    }
}

void testTextures() {
    G3 g;
    g.s.bus9.write8(IO + 0x240, 0x80);                                   // bank A as LCDC: write texels
    for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++)
        g.s.bus9.write16(0x06800000 + (y * 8 + x) * 2, x < 4 ? (0x8000 | 0x001F) : (0x8000 | 0x7C00));   // red | blue halves
    g.s.bus9.write8(IO + 0x240, 0x83);                                   // bank A -> texture slot 0
    g.s.bus9.write32(IO + 0x60, 1);                                      // DISP3DCNT: texturing on
    g.cmd(0x29, {kFront}); g.cmd(0x20, {0x7FFF});
    g.cmd(0x2A, {(7u << 26)});                                           // direct color, 8x8, base 0
    g.cmd(0x40, {1});                                                    // quads
    auto tv = [&](int s, int t, int x, int y) { g.cmd(0x22, {pack16(s, t)}); g.vtx(x, y); };
    tv(0, 128, -2048, -2048); tv(128, 128, 2048, -2048); tv(128, 0, 2048, 2048); tv(0, 0, -2048, 2048);
    g.cmd(0x41); g.show();
    CHECK_EQ(g.px(80, 96), 0xFF0000FFu);        // left half: red texels
    CHECK_EQ(g.px(180, 96), 0xFFFF0000u);       // right half: blue texels
    CHECK_EQ(g.px(30, 96), 0xFFFF0000u);        // outside the quad: 2D backdrop (blue)

    // 256-color palettized texture with color 0 transparent
    G3 p;
    p.s.bus9.write8(IO + 0x240, 0x80); p.s.bus9.write8(IO + 0x244, 0x80);   // A, E as LCDC
    for (int i = 0; i < 64; i++) p.s.bus9.write8(0x06800000 + i, (i & 1) ? 7 : 0);
    p.s.bus9.write16(0x06880000 + 7 * 2, 0x03E0);                           // palette entry 7 = green (bank E)
    p.s.bus9.write8(IO + 0x240, 0x83); p.s.bus9.write8(IO + 0x244, 0x83);   // A -> tex slot 0, E -> tex palette
    p.s.bus9.write32(IO + 0x60, 1);
    p.cmd(0x29, {kFront}); p.cmd(0x20, {0x7FFF});
    p.cmd(0x2A, {(4u << 26) | (1u << 29)});                                  // 256 colors, color 0 transparent
    p.cmd(0x2B, {0});
    p.cmd(0x40, {1});
    auto tv2 = [&](int s, int t, int x, int y) { p.cmd(0x22, {pack16(s, t)}); p.vtx(x, y); };
    tv2(0, 128, -2048, -2048); tv2(128, 128, 2048, -2048); tv2(128, 0, 2048, 2048); tv2(0, 0, -2048, 2048);
    p.cmd(0x41); p.show();
    // texels alternate transparent/green along x: some columns show green, the others the 2D backdrop
    int greens = 0, blues = 0;
    for (int x = 66; x < 190; x++) { uint32_t c = p.px(x, 96); if (c == 0xFF00FF00u) greens++; else if (c == 0xFFFF0000u) blues++; }
    CHECK(greens > 40 && blues > 40);
}

void testBlendingAndEffects() {
    {   // translucent over opaque
        G3 g;
        g.s.bus9.write32(IO + 0x60, 8);                                       // alpha blending on
        g.tri(kFront, 0x03E0, -3000, -3000, 3000, -3000, 0, 3500, 0x100);      // opaque green behind
        g.tri(0x00100080, 0x001F, -2048, -2048, 2048, -2048, 0, 2048, -0x100);// red, alpha 16
        g.show();
        uint32_t c = g.px(128, 96);
        int r = c & 0xFF, gg = (c >> 8) & 0xFF;
        CHECK(r > 100 && r < 160 && gg > 100 && gg < 160);                     // roughly half red, half green
        // without alpha blending enabled the polygon is opaque
        G3 o;
        o.tri(kFront, 0x03E0, -3000, -3000, 3000, -3000, 0, 3500, 0x100);
        o.tri(0x00100080, 0x001F, -2048, -2048, 2048, -2048, 0, 2048, -0x100);
        o.show();
        CHECK_EQ(o.px(128, 96), 0xFF0000FFu);
    }
    {   // edge marking outlines polygons that differ in ID from their surroundings
        G3 g;
        g.s.bus9.write32(IO + 0x60, 0x20);
        g.s.bus9.write16(IO + 0x330, 0x7FFF);                                  // edge color 0 = white
        g.s.bus9.write32(IO + 0x350, 0x05000000u);                             // clear: transparent, polygon ID 5
        g.tri(kFront, 0x001F, -2048, -2048, 2048, -2048, 0, 2048);
        g.show();
        CHECK_EQ(g.px(128, 96), 0xFF0000FFu);                                  // interior unchanged
        CHECK_EQ(g.px(128, 143), 0xFF0000FFu);                                 // last polygon row stays red: desmume marks the FARTHER pixel...
        CHECK_EQ(g.px(128, 144), 0xFFFFFFFFu);                                 // ...i.e. the clear-plane pixel below, in the polygon's edge colour
    }
    {   // with anti-aliasing enabled edge marks are half transparent (alpha 16) instead of opaque
        G3 g;
        g.s.bus9.write32(IO + 0x60, 0x30);
        g.s.bus9.write16(IO + 0x50, 0x2000);                                   // backdrop is a blend second target (3D alpha applies)
        g.s.bus9.write16(IO + 0x330, 0x7FFF);
        g.s.bus9.write32(IO + 0x350, 0x05000000u);
        g.tri(kFront, 0x001F, -2048, -2048, 2048, -2048, 0, 2048);
        g.show();
        uint32_t e = g.px(128, 144);
        CHECK(e != 0xFFFFFFFFu && e != 0xFFFF0000u && (e >> 24) == 0xFF);                  // neither opaque white nor the plain backdrop
    }
    {   // VTX_DIFF adds the sign-extended 10-bit delta unscaled (desmume): 3 vertices built via VTX_16 + two diffs
        G3 g;
        g.cmd(0x29, {kFront}); g.cmd(0x20, {0x001F}); g.cmd(0x40, {0});
        g.vtx(-2048, -2048, 0);
        g.cmd(0x28, {(uint32_t)(0x1FF) | (0u << 10)});          // dx = +511 raw
        g.cmd(0x28, {(uint32_t)(0x200 << 10)});                  // dy = -512 raw
        g.cmd(0x41); g.show();
        // x moved by only +511/4096 (~0.12), so the three vertices stay within a tiny sliver: nothing large is drawn
        int lit = 0; for (int y = 0; y < 192; y++) for (int x = 0; x < 256; x++) if (g.px(x, y) == 0xFF0000FFu) lit++;
        CHECK(lit < 64);
    }
    {   // shadow volumes (Mario Kart DS kart selector): the mask (ID 0, behind the ground) sets the stencil, the shadow
        // polygon (ID 1, in front of the ground) then darkens only where the stencil is set
        G3 g;
        g.s.bus9.write32(IO + 0x60, 0x08);                                         // alpha blending on
        g.tri(kFront, 0x001F, -4096, -4096, 4096, -4096, 0, 4096, 0);              // red ground at z = 0
        g.tri(0x001000B0, 0, -1024, -1024, 1024, -1024, 0, 1024, 0x800);           // mask: mode 3, ID 0, behind the ground
        g.tri(0x011000B0, 0, -2048, -2048, 2048, -2048, 0, 2048, -0x800);          // shadow: mode 3, ID 1, in front
        g.cmd(0x50, {1}); g.s.runFrame(); g.s.runFrame();                          // manual sort: keep submission order
        uint32_t ground = g.px(128, 150);
        CHECK_EQ(ground, 0xFF0000FFu);                                             // outside the shadow polygon: untouched
        uint32_t inShadow = g.px(128, 100);
        CHECK(inShadow != ground && (inShadow & 0xFF) < 0xC0 && (inShadow & 0xFF) > 0x20);   // darkened red
        uint32_t outsideMask = g.px(128, 60);                                      // inside the shadow polygon, outside the mask
        CHECK_EQ(outsideMask, ground);
    }
    {   // T-junction: edge AB is shared whole by one triangle and split at M (exactly on AB) by two others. With screen
        // vertices rounded to whole pixels M leaves the line and a one-pixel crack shows the backdrop (the black bars seen
        // on terrain in Pokemon Diamond/Platinum); desmume keeps sub-pixel positions.
        G3 g;
        g.tri(kFront, 0x001F, -1000, -3000, 3000, 0, 1700, 2300);        // R1: A, C, B
        g.tri(kFront, 0x001F, -1000, -3000, -190, -1410, -3000, 500);    // L1: A, M, D   (M = A + 0.3 * (B - A))
        g.tri(kFront, 0x001F, -190, -1410, 1700, 2300, -3000, 500);      // L2: M, B, D
        g.show();
        int cracks = 0;
        for (int y = 0; y < 192; y++) {
            int first = -1, last = -1;
            for (int x = 0; x < 256; x++) if (g.px(x, y) != 0xFFFF0000u) { if (first < 0) first = x; last = x; }
            for (int x = first; first >= 0 && x <= last; x++) if (g.px(x, y) == 0xFFFF0000u) cracks++;
        }
        CHECK_EQ(cracks, 0);
    }
    {   // Mario Kart DS runs with DISP3DCNT bit 3 (alpha blending) clear: translucent pixels still keep their alpha, so a
        // shadow darkens the 2D background behind the 3D layer instead of being drawn opaque black
        G3 g;
        g.s.bus9.write16(IO + 0x50, 0x2000);                                       // BLDCNT: backdrop is the second target
        g.tri(0x011000B0, 0, -2048, -2048, 2048, -2048, 0, 2048, 0);               // translucent mode-3 shadow with no mask: draws nothing
        g.tri(kFront, 0, -2048, -2048, 2048, -2048, 0, 2048, 0);
        g.show();
        uint32_t plain = g.px(128, 100);
        G3 h;
        h.s.bus9.write16(IO + 0x50, 0x2000);
        h.tri(0x001000A0, 0, -2048, -2048, 2048, -2048, 0, 2048, 0);               // alpha 16, normal polygon, blending disabled
        h.show();
        uint32_t t16 = h.px(128, 100);
        CHECK(t16 != 0xFF000000u);                                                  // not opaque black
        CHECK(((t16 >> 16) & 0xFF) > 0x20);                                         // backdrop blue shows through
        (void)plain;
    }
    {   // toon shading: the red channel indexes the toon table
        G3 g;
        g.s.bus9.write16(IO + 0x380 + 31 * 2, 0x03E0);                         // toon[31] = green
        g.tri(0x001F00A0, 0x001F, -2048, -2048, 2048, -2048, 0, 2048);         // polygon mode 2 (toon)
        g.show();
        CHECK_EQ(g.px(128, 96), 0xFF00FF00u);
    }
    {   // fog pulls distant pixels toward the fog color
        G3 g;
        g.s.bus9.write32(IO + 0x60, 0x80);                                     // fog on
        g.s.bus9.write32(IO + 0x358, 0x0000 | 0x7C00 | (31u << 16));           // fog color blue, alpha 31
        for (int i = 0; i < 32; i++) g.s.bus9.write8(IO + 0x360 + i, 127);     // full density everywhere
        g.s.bus9.write32(IO + 0x35C, 0);
        g.tri(kFront | 0x8000, 0x001F, -2048, -2048, 2048, -2048, 0, 2048);    // polygon participates in fog
        g.show();
        CHECK(g.px(128, 96) != 0xFF0000FFu);
        CHECK((g.px(128, 96) >> 16 & 0xFF) > 0xE0);                            // essentially the fog color
    }
}

void testLighting() {
    auto lit = [](int normalZ) {
        G3 g;
        g.cmd(0x32, {(uint32_t)(0x200u << 20)});                               // light 0 direction (0,0,-1)
        g.cmd(0x33, {0x7FFF});                                                 // light 0 color: white
        g.cmd(0x30, {0x7FFFu});                                                // diffuse white, ambient black
        g.cmd(0x31, {0});
        g.cmd(0x29, {kFront | 1});                                             // light 0 enabled
        g.cmd(0x40, {0});
        g.cmd(0x21, {(uint32_t)((normalZ & 0x3FF) << 20)});                    // normal
        g.vtx(-2048, -2048); g.vtx(2048, -2048); g.vtx(0, 2048);
        g.cmd(0x41); g.show();
        return g.px(128, 96);
    };
    uint32_t facing = lit(511), away = lit(-511);
    int r = facing & 0xFF;
    CHECK(r > 0xE0);                          // surface facing the light is nearly fully lit
    CHECK_EQ(away, 0xFF000000u);              // facing away: unlit (black, no emission/ambient)
}

void testGeometryFifoDma() {
    G3 g;
    // a display list: triangle (attr, color, begin, 3 vertices, end) as packed commands
    uint32_t list[] = {
        0x29 | (0x20 << 8) | (0x40 << 16) | (0x23u << 24),  kFront, 0x001F, 0,  pack16(-2048, -2048), 0,
        0x23 | (0x23 << 8) | (0x41 << 16),                  pack16(2048, -2048), 0, pack16(0, 2048), 0,
    };
    for (size_t i = 0; i < sizeof list / 4; i++) g.s.bus9.write32(0x02001000 + 4 * i, list[i]);
    g.s.bus9.write32(IO + 0xD4, 0x02001000);
    g.s.bus9.write32(IO + 0xD8, IO + 0x400);
    g.s.bus9.write32(IO + 0xDC, (uint32_t)(sizeof list / 4) | (2u << 21) | (1u << 26) | (7u << 27) | (1u << 31));
    g.show();
    CHECK_EQ(g.px(128, 96), 0xFF0000FFu);
    CHECK_EQ(g.s.bus9.read32(IO + 0xDC) >> 31, 0);                            // DMA completed
    CHECK((g.s.bus9.read32(IO + 0x600) & (1u << 26)) != 0);                   // FIFO reports empty
}

void testProjectionAndClipping() {
    G3 g;
    // perspective-style projection: w = -z (row 2 column 3 = -1.0): points at z = -2 are scaled by 1/2
    g.cmd(0x10, {0});
    g.cmd(0x16, {0x1000, 0, 0, 0,   0, 0x1000, 0, 0,   0, 0, 0x1000, (uint32_t)-0x1000,   0, 0, 0, 0});
    g.cmd(0x10, {1});
    g.tri(kFront, 0x001F, -4096, -4096, 4096, -4096, 0, 4096, -0x2000);        // at z=-2: appears half size
    g.show();
    CHECK_EQ(g.px(128, 96), 0xFF0000FFu);
    CHECK_EQ(g.px(40, 150), 0xFFFF0000u);                                      // a full-size triangle would cover this; the half-size one doesn't
    // a triangle entirely behind the near plane (w <= 0) draws nothing
    G3 b;
    b.cmd(0x10, {0});
    b.cmd(0x16, {0x1000, 0, 0, 0,   0, 0x1000, 0, 0,   0, 0, 0x1000, (uint32_t)-0x1000,   0, 0, 0, 0});
    b.cmd(0x10, {1});
    b.tri(kFront, 0x001F, -4096, -4096, 4096, -4096, 0, 4096, 0x2000);         // z=+2 -> w=-2: behind the camera
    b.show();
    CHECK_EQ(b.px(128, 96), 0xFFFF0000u);
    // a triangle partly off-screen is clipped, not dropped
    G3 c;
    c.tri(kFront, 0x001F, -4096, -4096, 12288, -4096, -4096, 12288);
    c.show();
    CHECK_EQ(c.px(30, 150), 0xFF0000FFu);
    // viewport restricts drawing to a sub-rectangle (x 0..127, y 0..95 measured from the bottom)
    G3 v;
    v.cmd(0x60, {(uint32_t)(0 | (0 << 8) | (127 << 16) | (95 << 24))});
    v.tri(kFront, 0x001F, -4096, -4096, 4096, -4096, 0, 4096);
    v.show();
    CHECK_EQ(v.px(64, 150), 0xFF0000FFu);                                      // inside the lower-left quarter
    CHECK_EQ(v.px(200, 50), 0xFFFF0000u);                                      // outside it
}

void testRenderingGates() {
    G3 g;
    g.s.bus9.write16(IO + 0x304, 0x820B);                                      // rendering engine (bit 2) off
    g.tri(kFront, 0x001F, -2048, -2048, 2048, -2048, 0, 2048);
    g.show();
    CHECK_EQ(g.px(128, 96), 0xFFFF0000u);
    // no SWAP_BUFFERS: nothing is shown
    G3 h;
    h.cmd(0x29, {kFront}); h.cmd(0x20, {0x001F}); h.cmd(0x40, {0});
    h.vtx(-2048, -2048); h.vtx(2048, -2048); h.vtx(0, 2048); h.cmd(0x41);
    h.s.runFrame(); h.s.runFrame();
    CHECK_EQ(h.px(128, 96), 0xFFFF0000u);
    // the image persists across frames until the next swap
    h.cmd(0x50, {0}); h.s.runFrame(); h.s.runFrame();
    CHECK_EQ(h.px(128, 96), 0xFF0000FFu);
    h.s.runFrame();
    CHECK_EQ(h.px(128, 96), 0xFF0000FFu);
}

} // namespace

// Guard: facing must stay correct for a polygon that crosses the near plane (some vertices behind the eye), whichever
// vertex the polygon starts with.
void testFacingAcrossNearPlane() {
    for (int rot = 0; rot < 4; rot++) {
        for (int wantBack = 0; wantBack < 2; wantBack++) {
            G3 g;
            g.cmd(0x10, {0});
            g.cmd(0x16, {0x1000, 0, 0, 0,  0, 0x1000, 0, 0,  0, 0, (uint32_t)-4179, (uint32_t)-0x1000,  0, 0, (uint32_t)-8275, 0});   // perspective
            g.cmd(0x10, {1}); g.cmd(0x15);
            int xs[4] = {-4096, 4096, 4096, -4096}, zs[4] = {8192, 8192, -20480, -20480};   // CCW seen from the camera above the floor
            g.cmd(0x29, {wantBack ? kBack : kFront}); g.cmd(0x20, {0x1F}); g.cmd(0x40, {1});
            for (int k = 0; k < 4; k++) { int i = (k + rot) & 3; g.vtx(xs[i], -4096, zs[i]); }
            g.cmd(0x41);
            g.show();
            bool drawn = g.px(128, 170) != g.px(128, 10);
            CHECK_EQ(drawn, wantBack == 0);   // it is front-facing: drawn with the front flag, culled with only the back flag
        }
    }
}

// Regression (NSMB / Mario Kart DS washed-out models): with BLDCNT set to alpha-blend BG0 over everything, an opaque 3D pixel
// must stay opaque. The 3D layer blends by its own polygon alpha, never by BLDALPHA's EVA/EVB on top.
void testThreeDLayerIgnoresBldalpha() {
    G3 g;
    g.s.bus9.write16(IO + 0x50, (1 << 6) | 0x01 | (0x20 << 8));   // alpha blend, first target BG0, second target backdrop
    g.s.bus9.write16(IO + 0x52, 0x1010);                           // EVA = EVB = 16 (a plain sum would saturate)
    g.tri(kFront, 0x001F, -0x800, -0x800, 0x800, -0x800, 0, 0x800);   // opaque red triangle over the blue backdrop
    g.show();
    CHECK_EQ(g.px(128, 120), 0xFF0000FFu);   // pure red, not red + blue
}

void runGpu3dTests() {
    testMatrices();
    testTriangleAndCulling();
    testDepthAndInterpolation();
    testTextures();
    testBlendingAndEffects();
    testLighting();
    testGeometryFifoDma();
    testProjectionAndClipping();
    testRenderingGates();
    testFacingAcrossNearPlane();
    testThreeDLayerIgnoresBldalpha();
}
