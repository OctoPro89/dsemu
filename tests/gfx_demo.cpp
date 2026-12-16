// Renders a showcase scene through the normal register/memory interface and writes a PPM
// (both screens stacked). Also reports rendering speed.   usage: dsemu_gfxdemo out.ppm [frames_for_timing]
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include "system.h"

using namespace dsemu;
constexpr uint32_t IO = 0x04000000;

static uint16_t rgb(int r, int g, int b) { return (uint16_t)(r | (g << 5) | (b << 10)); }

int main(int argc, char** argv) {
    NdsSystem s;
    s.cpu9.halted = s.cpu7.halted = true;
    auto& b = s.bus9;
    b.write16(IO + 0x304, 0x820F);

    // ---- VRAM banks: A = BG (A), B = OBJ (A), C = BG (B), D = OBJ (B)
    b.write8(IO + 0x240, 0x81); b.write8(IO + 0x241, 0x82); b.write8(IO + 0x242, 0x84); b.write8(IO + 0x243, 0x84 + 0);
    b.write8(IO + 0x243, 0x84);   // D -> OBJ engine B (MST 4)

    // ---- Engine A palettes
    b.write16(0x05000000, rgb(2, 3, 8));                              // backdrop: dark blue
    for (int i = 1; i < 16; i++) {                                    // BG palette 0: rainbow ramp
        double h = (i - 1) / 15.0 * 5.0; int r = 0, g = 0, bl = 0; double f = h - std::floor(h);
        switch ((int)h % 6) { case 0: r = 31; g = (int)(31 * f); break; case 1: r = (int)(31 * (1 - f)); g = 31; break;
            case 2: g = 31; bl = (int)(31 * f); break; case 3: g = (int)(31 * (1 - f)); bl = 31; break;
            case 4: bl = 31; r = (int)(31 * f); break; default: r = 31; bl = (int)(31 * (1 - f)); }
        b.write16(0x05000000 + i * 2, rgb(r, g, bl));
    }
    for (int i = 16; i < 256; i++) b.write16(0x05000000 + i * 2, rgb(i >> 3, 31 - (i >> 3), (i & 7) * 4));  // smooth 256-color ramp
    for (int i = 1; i < 16; i++) b.write16(0x05000200 + i * 2, rgb(31, i * 2, 31 - i * 2));                  // OBJ palette 0
    for (int i = 1; i < 16; i++) b.write16(0x05000200 + 32 + i * 2, rgb(i * 2, 31, i * 2));                  // OBJ palette 1

    // ---- BG0: border frame (tile 1 = solid), interior transparent
    for (int r = 0; r < 8; r++) b.write32(0x06000000 + 1 * 32 + r * 4, 0x33333333);
    for (int ty = 0; ty < 24; ty++) for (int tx = 0; tx < 32; tx++)
        b.write16(0x06002000 + (ty * 32 + tx) * 2, (ty == 0 || ty == 23 || tx == 0 || tx == 31) ? 1 : 0);
    // ---- BG1: translucent vertical stripes (tile 2: columns alternate index 9/0)
    for (int r = 0; r < 8; r++) b.write32(0x06000000 + 2 * 32 + r * 4, 0x90909090);
    for (int ty = 0; ty < 32; ty++) for (int tx = 0; tx < 32; tx++) b.write16(0x06002800 + (ty * 32 + tx) * 2, 2);
    // ---- BG2: rotating 256-color checker (affine, 128x128 map of tiles 4/5)
    for (int t = 0; t < 2; t++) for (int py = 0; py < 8; py++) for (int px = 0; px < 8; px++)
        b.write8(0x06004000 + (4 + t) * 64 + py * 8 + px, (uint8_t)(t == 0 ? 16 + px * 3 + py * 3 : 150 + px * 3 + py * 3));
    for (int ty = 0; ty < 16; ty++) for (int tx = 0; tx < 16; tx++) b.write8(0x06003000 + ty * 16 + tx, 4 + ((tx + ty) & 1));
    double ang = 30 * 3.14159265 / 180, sc = 0.75;
    int pa = (int)(std::cos(ang) * sc * 256), pb = (int)(-std::sin(ang) * sc * 256), pc = (int)(std::sin(ang) * sc * 256), pd = pa;
    b.write16(IO + 0x20, pa); b.write16(IO + 0x22, pb); b.write16(IO + 0x24, pc); b.write16(IO + 0x26, pd);
    int cx = 128, cy = 96, ux = 64 << 8, uy = 64 << 8;
    b.write32(IO + 0x28, ux - pa * cx - pb * cy); b.write32(IO + 0x2C, uy - pc * cx - pd * cy);
    b.write16(IO + 0x08, (4 << 8) | 1);                                 // BG0: screen base 4 (0x2000), prio 1
    b.write16(IO + 0x0A, (5 << 8) | 0 | 0);                             // BG1: screen base 5 (0x2800), prio 0
    b.write16(IO + 0x0C, (6 << 8) | (2 << 2) | 0x2000 | 2);             // BG2: affine 128x128, screen base 6 (0x3000), char base 2 (0x8000?), wrap, prio 2
    // BG1 and BG2 tile data live in different char bases: BG1 uses char base 0 (tile 2), BG2 char base 1 (0x4000)
    b.write16(IO + 0x0C, (6 << 8) | (1 << 2) | 0x2000 | 2);
    b.write16(IO + 0x50, (1 << 6) | (1 << 1) | (1 << 8) | (1 << 10));  // alpha: BG1 over BG0/BG2
    b.write16(IO + 0x52, (10 << 8) | 6);
    // window 0 in the middle: no BG1 overlay inside
    b.write16(IO + 0x40, (90 << 8) | 166); b.write16(IO + 0x44, (60 << 8) | 130);
    b.write16(IO + 0x48, 0x3D); b.write16(IO + 0x4A, 0x3F);
    b.write32(IO, (1u << 16) | 2 | 0x100 | 0x200 | 0x400 | 0x1000 | 0x2000 | 0x10);   // mode 2, BG0-2, OBJ(1D), WIN0

    // ---- Sprites (OBJ tile data at 0x06400000, 1D mapping)
    for (int i = 0; i < 128; i++) { b.write16(0x07000000 + i * 8, 0x200); }
    for (int t = 0; t < 4; t++) for (int r = 0; r < 8; r++) {            // 16x16 sprite: gradient tiles
        uint32_t w = 0; for (int c = 0; c < 8; c++) w |= (uint32_t)(1 + ((c + r + t * 3) % 15)) << (c * 4);
        b.write32(0x06400000 + t * 32 + r * 4, w);
    }
    auto oam = [&](int i, uint16_t a0, uint16_t a1, uint16_t a2) { b.write16(0x07000000 + i * 8, a0); b.write16(0x07000000 + i * 8 + 2, a1); b.write16(0x07000000 + i * 8 + 4, a2); };
    oam(0, 20, 14 | (1 << 14), 0);                                       // plain 16x16
    oam(1, 100 | 0x100 | 0x200, 40 | (1 << 9) | (1 << 14), 0);           // rot/scale, double-size box (32x32), group 1
    double a2 = 45 * 3.14159265 / 180;
    b.write16(0x07000000 + 1 * 32 + 6, (int)(std::cos(a2) * 256));  b.write16(0x07000000 + 1 * 32 + 14, (int)(std::sin(a2) * 256));
    b.write16(0x07000000 + 1 * 32 + 22, (int)(-std::sin(a2) * 256)); b.write16(0x07000000 + 1 * 32 + 30, (int)(std::cos(a2) * 256));
    oam(4, 30 | (1 << 10), 200 | (1 << 14), 0 | (1 << 12));             // semi-transparent, palette 1
    oam(5, 120, 220 | 0x1000 | (1 << 14), 0);                            // h-flipped

    // ---- Engine B: direct-color gradient bitmap on BG2 (BG B VRAM = bank C), a sprite from bank D, brightness
    b.write16(0x05000400, rgb(0, 0, 0));
    for (int y = 0; y < 192; y++) for (int x = 0; x < 256; x++)
        b.write16(0x06200000 + (y * 256 + x) * 2, 0x8000 | rgb(x >> 3, y >> 3, ((x + y) >> 4) & 31));
    b.write32(IO + 0x1000, (1u << 16) | 5 | 0x400 | 0x1000 | 0x10);
    b.write16(IO + 0x100C, (1 << 14) | 0x84);
    b.write16(IO + 0x1020, 0x100); b.write16(IO + 0x1026, 0x100);
    for (int r = 0; r < 8; r++) b.write32(0x06600000 + r * 4, 0x77777777 * 0 + 0x11111111 * 1);
    b.write16(0x05000600 + 2, rgb(31, 31, 0));
    for (int i = 0; i < 128; i++) b.write16(0x07000400 + i * 8, 0x200);
    b.write16(0x07000400, 80); b.write16(0x07000402, 120); b.write16(0x07000404, 0);
    b.write16(IO + 0x106C, (2 << 14) | 4);                                // master brightness: darken a little

    s.runFrame();
    s.runFrame();

    if (argc > 1) {
        FILE* f = std::fopen(argv[1], "wb");
        std::fprintf(f, "P6\n256 384\n255\n");
        for (int e : { s.topEngine(), 1 - s.topEngine() }) {
            const uint32_t* px = s.framebuffer(e);
            for (int i = 0; i < 256 * 192; i++) { unsigned char c[3] = { (unsigned char)(px[i] & 255), (unsigned char)((px[i] >> 8) & 255), (unsigned char)((px[i] >> 16) & 255) }; std::fwrite(c, 1, 3, f); }
        }
        std::fclose(f);
    }
    int frames = argc > 2 ? std::atoi(argv[2]) : 0;
    if (frames) {
        auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < frames; i++) s.runFrame();
        double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::printf("%d frames of this scene (CPUs parked): %.3fs  = %.1f fps, %.2f ms/frame\n", frames, sec, frames / sec, 1000 * sec / frames);
    }
}
