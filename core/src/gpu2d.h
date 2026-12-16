#pragma once
// The two 2D engines (A = main, B = sub). Rendered one scanline at a time, using the register values
// in effect at that moment, so per-scanline effects (HBlank DMA/IRQ tricks) work.
#include <cstdint>
#include <vector>
#include "nds_bus.h"

namespace dsemu {

class Gpu2D {
public:
    explicit Gpu2D(NdsMemory& m);

    void startFrame();                 // reload the affine reference points (start of each frame)
    void renderLine(int y);            // y = 0..191: render this line for both engines
    void set3dSource(const uint32_t* buf) { src3d_ = buf; }   // 256x192 from Gpu3D::frame()
    void latchRef(int eng, int bg);    // BGxX/BGxY written (bg = 2 or 3): reload that internal reference point

    // 256x192 pixels, 0xAABBGGRR, for engine 0 (A) or 1 (B). Which one is on the top screen is POWCNT1.
    const uint32_t* framebuffer(int eng) const { return fb_[eng].data(); }

private:
    struct Line {
        uint32_t bg[4][256];   // bit 31 = opaque, bits 0-14 = BGR555
        uint32_t obj[256];     // bit 31 opaque, 0-14 color, 16-17 priority, 20 semi-transparent
        uint8_t objWin[256];
    };

    uint16_t r16(int eng, uint32_t off) const { uint16_t v; std::memcpy(&v, &m_.io9[eng * 0x1000 + off], 2); return v; }
    uint32_t r32(int eng, uint32_t off) const { uint32_t v; std::memcpy(&v, &m_.io9[eng * 0x1000 + off], 4); return v; }

    void renderEngine(int eng, int y);
    void renderGraphics(int eng, int y, uint32_t dispcnt, uint32_t* out);
    void renderText(int eng, int bg, int y, uint32_t dispcnt, uint32_t* line);
    void renderAffine(int eng, int bg, int y, uint32_t dispcnt, uint32_t* line, int type);
    void render3d(int y, uint32_t* line);
    void captureLine(int y, const uint32_t* out, uint32_t dispcnt);
    void renderObj(int eng, int y, uint32_t dispcnt, Line& L);
    void compose(int eng, int y, uint32_t dispcnt, const Line& L, uint32_t* out);

    NdsMemory& m_;
    std::vector<uint32_t> fb_[2];
    int32_t ref_[2][2][2] = {};   // [engine][BG2/BG3][x/y], 24.8 fixed point
    int mosH_ = 1, mosV_ = 1;
    const uint32_t* src3d_ = nullptr;
    bool capActive_ = false;   // display capture armed for this frame (latched at the start of the frame)
};

} // namespace dsemu
