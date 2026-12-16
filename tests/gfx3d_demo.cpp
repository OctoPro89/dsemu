// Renders a showcase 3D scene (lit, textured, rotating cube + translucent quad) through the real command
// interface and writes a PPM. usage: dsemu_gfx3ddemo out.ppm [angle_degrees] [timing_frames]
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include "system.h"
using namespace dsemu;
constexpr uint32_t IO = 0x04000000;

static NdsSystem* S;
static void cmd(int op, std::initializer_list<uint32_t> p = {}) { S->bus9.write32(IO + 0x400, (uint32_t)op); for (uint32_t v : p) S->bus9.write32(IO + 0x400, v); }
static uint32_t pack16(int lo, int hi) { return (uint32_t)(lo & 0xFFFF) | ((uint32_t)(hi & 0xFFFF) << 16); }
static uint32_t fx(double v) { return (uint32_t)(int32_t)std::lround(v * 4096.0); }

int main(int argc, char** argv) {
    NdsSystem sys; S = &sys;
    sys.cpu9.halted = sys.cpu7.halted = true;
    auto& b = sys.bus9;
    double angle = argc > 2 ? std::atof(argv[2]) : 35.0;

    b.write16(IO + 0x304, 0x820F);
    b.write16(0x05000000, 0x4000);
    b.write32(IO, (1u << 16) | 0x100 | 0x08);
    // texture: 16x16 direct-color checker (bank A as texture slot 0)
    b.write8(IO + 0x240, 0x80);
    for (int y = 0; y < 16; y++) for (int x = 0; x < 16; x++) {
        bool c = ((x >> 2) + (y >> 2)) & 1;
        uint16_t col = c ? (0x8000 | (28 | (20 << 5) | (6 << 10))) : (0x8000 | (31 | (31 << 5) | (24 << 10)));
        b.write16(0x06800000 + (y * 16 + x) * 2, col);
    }
    b.write8(IO + 0x240, 0x83);
    b.write32(IO + 0x60, 1 | 8 | 0x20);                        // texturing, alpha blending, edge marking
    b.write16(IO + 0x330, 0x0000);                             // edge color: black
    b.write32(IO + 0x350, (31u << 16) | (6 << 0) | (10 << 5) | (22 << 10) | (7u << 24));   // clear: opaque blue-ish, id 7
    b.write32(IO + 0x354, 0x7FFF);

    // projection
    double fov = 60 * 3.14159265 / 180, f = 1.0 / std::tan(fov / 2), aspect = 256.0 / 192.0, n = 0.5, fa = 20;
    cmd(0x10, {0}); cmd(0x15);
    cmd(0x18, {fx(f / aspect), 0, 0, 0,  0, fx(f), 0, 0,  0, 0, fx((fa + n) / (n - fa)), fx(-1),  0, 0, fx(2 * fa * n / (n - fa)), 0});
    // light fixed in eye space
    cmd(0x10, {2}); cmd(0x15);
    cmd(0x32, {(uint32_t)((((int)(-0.4 * 512)) & 0x3FF) | ((((int)(-0.5 * 512)) & 0x3FF) << 10) | ((((int)(-0.77 * 512)) & 0x3FF) << 20))});
    cmd(0x33, {0x7FFF});
    cmd(0x30, {(uint32_t)(0x7FFF | (0x3DEF << 16))});          // diffuse white, ambient grey
    cmd(0x31, {0});
    // object transform: translate then rotate
    cmd(0x1C, {0, 0, fx(-4.5)});
    double a = angle * 3.14159265 / 180, ca = std::cos(a), sa = std::sin(a), cb = std::cos(a * 0.6), sb = std::sin(a * 0.6);
    // R = Rx(a*0.6) * Ry(a)  (row-vector convention: the matrix array is the transpose of the usual column form)
    double R[3][3] = {{ca, 0, -sa}, {sa * sb, cb, ca * sb}, {sa * cb, -sb, ca * cb}};
    cmd(0x1A, {fx(R[0][0]), fx(R[0][1]), fx(R[0][2]), fx(R[1][0]), fx(R[1][1]), fx(R[1][2]), fx(R[2][0]), fx(R[2][1]), fx(R[2][2])});

    cmd(0x2A, {7u << 26 | (1 << 20) | (1 << 23) | 0x10000 | 0x20000});   // direct color 16x16, repeat
    cmd(0x29, {0x001F0081 | 0x00000000});                       // light 0, front faces, id 0
    cmd(0x20, {0x7FFF});
    cmd(0x40, {1});
    struct Face { int v[4][3]; int n[3]; };
    const Face faces[6] = {
        {{{-1,-1, 1},{ 1,-1, 1},{ 1, 1, 1},{-1, 1, 1}}, { 0, 0, 1}},
        {{{ 1,-1,-1},{-1,-1,-1},{-1, 1,-1},{ 1, 1,-1}}, { 0, 0,-1}},
        {{{ 1,-1, 1},{ 1,-1,-1},{ 1, 1,-1},{ 1, 1, 1}}, { 1, 0, 0}},
        {{{-1,-1,-1},{-1,-1, 1},{-1, 1, 1},{-1, 1,-1}}, {-1, 0, 0}},
        {{{-1, 1, 1},{ 1, 1, 1},{ 1, 1,-1},{-1, 1,-1}}, { 0, 1, 0}},
        {{{-1,-1,-1},{ 1,-1,-1},{ 1,-1, 1},{-1,-1, 1}}, { 0,-1, 0}},
    };
    const int tc[4][2] = {{0, 16}, {16, 16}, {16, 0}, {0, 0}};
    for (const Face& fc : faces) {
        for (int i = 0; i < 4; i++) {
            cmd(0x21, {(uint32_t)(((fc.n[0] * 511) & 0x3FF) | (((fc.n[1] * 511) & 0x3FF) << 10) | (((fc.n[2] * 511) & 0x3FF) << 20))});
            cmd(0x22, {pack16(tc[i][0] * 16, tc[i][1] * 16)});
            cmd(0x23, {pack16(fc.v[i][0] * 0x1000, fc.v[i][1] * 0x1000), (uint32_t)(fc.v[i][2] * 0x1000) & 0xFFFF});
        }
    }
    cmd(0x41);

    // translucent quad in front, no lighting, untextured, different polygon ID
    cmd(0x15);
    cmd(0x1C, {fx(1.1), fx(-0.6), fx(-2.6)});
    cmd(0x2A, {0});
    cmd(0x29, {0x00100080 | (3u << 24)});                       // alpha 16, front faces, id 3
    cmd(0x20, {0x03E0 | (4 << 10)});
    cmd(0x40, {1});
    cmd(0x23, {pack16(-0x1000, -0x1000), 0}); cmd(0x23, {pack16(0x1000, -0x1000), 0});
    cmd(0x23, {pack16(0x1000, 0x1000), 0}); cmd(0x23, {pack16(-0x1000, 0x1000), 0});
    cmd(0x41);
    cmd(0x50, {0});

    sys.runFrame(); sys.runFrame();
    if (argc > 1) {
        FILE* fp = std::fopen(argv[1], "wb");
        std::fprintf(fp, "P6\n256 192\n255\n");
        const uint32_t* px = sys.framebuffer(0);
        for (int i = 0; i < 256 * 192; i++) { unsigned char c[3] = {(unsigned char)(px[i] & 255), (unsigned char)((px[i] >> 8) & 255), (unsigned char)((px[i] >> 16) & 255)}; std::fwrite(c, 1, 3, fp); }
        std::fclose(fp);
    }
    int frames = argc > 3 ? std::atoi(argv[3]) : 0;
    if (frames) {   // re-render the same scene every frame to measure rasterizer cost
        auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < frames; i++) { cmd(0x50, {0}); sys.runFrame(); }
        double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::printf("%d frames: %.2f ms/frame (includes 2D + CPUs parked)\n", frames, 1000 * sec / frames);
    }
}
