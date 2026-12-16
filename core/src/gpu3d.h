#pragma once
// The 3D engine: a geometry engine (command FIFO, matrix stacks, vertex transform, lighting, clipping) and a
// software scanline rasterizer (textures, toon/highlight, alpha blending, fog, edge marking).
//
// Simplifications: geometry commands execute instantly (the FIFO never fills), rendering happens in one go at
// the VBlank after SWAP_BUFFERS, and the rasterizer uses floating point internally rather than the hardware's
// exact fixed-point steps. Not implemented: shadow-polygon stencil, anti-aliasing, rear-plane bitmap mode.
#include <cstdint>
#include <string>
#include <vector>
#include "nds_bus.h"

namespace dsemu {

class Gpu3D {
public:
    explicit Gpu3D(NdsMemory& m);

    void writePort(uint32_t off, uint32_t v);        // off = 0x400..0x5FF: GXFIFO and the direct command registers
    uint32_t readReg(uint32_t off) const;            // 0x600 GXSTAT, 0x604 counts, 0x620.. test/matrix results
    void writeStatus(uint32_t v);                    // GXSTAT: error acknowledge, IRQ mode
    uint32_t irqMode() const { return gxstat_ >> 30; }

    // The command FIFO is modelled only as a count of words the geometry engine has not yet 'popped'. Commands execute at
    // once, but the pops are spread over several ticks so the FIFO interrupt is re-asserted after software has cleared it
    // (the SDK's DMA chunker clears the request right after starting each chunk; a single one-shot IRQ could be swallowed).
    void drainFifo(uint32_t maxWords, bool& popped, bool& nowEmpty) {
        popped = fifoWords_ > 0;
        uint32_t n = fifoWords_ < maxWords ? fifoWords_ : maxWords;
        fifoWords_ -= n;
        nowEmpty = popped && fifoWords_ == 0;
    }
    bool fifoEmpty() const { return fifoWords_ == 0; }
    void vblank();                                   // render the buffer queued by SWAP_BUFFERS, if any
    // 256x192: bit 31 = pixel present, bits 16-20 alpha (0-31), bits 0-14 BGR555
    const uint32_t* frame() const { return out_.data(); }
    std::string report() const;   // usage statistics for diagnostics

private:
    struct Mat { int32_t m[16]; };
    struct Vtx { int32_t x, y, z, w; int32_t r, g, b; int32_t s, t; };       // clip space (20.12), colors 0-31, texcoords 12.4
    struct SVtx { double sx, sy; double zn, invW; double r, g, b, s, t; };      // screen space
    struct Poly {
        int n = 0; SVtx v[10];
        uint32_t attr = 0, tex = 0, pltt = 0;
        int alpha = 31, id = 0;
        bool wire = false;
    };

    // ---- geometry
    void pushWord(uint32_t v);
    void exec(int cmd, const uint32_t* p);
    void mtxApply(const Mat& m, bool pos, bool vec);
    void submitVertex();
    void addVertex(const Vtx& v);
    void emitPolygon(const Vtx* v, int n);
    void lighting(int32_t nx, int32_t ny, int32_t nz);
    Vtx transform(int32_t x, int32_t y, int32_t z);
    const Mat& clipMatrix();
    bool boxTest(const uint32_t* p);

    // ---- rendering
    void render();
    void renderImpl();
    void drawPoly(const Poly& p, bool depthW);
    void drawWire(const Poly& p, bool depthW);
    bool shade(const Poly& p, double invW, double r, double g, double b, double s, double t,
               int& outR, int& outG, int& outB, int& outA);
    void plotPixel(const Poly& p, int x, int y, int depth, int R, int G, int B, int A);
    bool texel(uint32_t texParam, uint32_t pltt, int s, int t, int& r, int& g, int& b, int& a);
    uint8_t vr8(uint32_t addr) const;
    uint16_t vr16(uint32_t addr) const;
    uint16_t pal16(uint32_t addr) const;

    NdsMemory& m_;
    uint32_t d3_ = 0;   // DISP3DCNT sampled at render time
    uint32_t rd32(uint32_t off) const { uint32_t v; std::memcpy(&v, &m_.io9[off], 4); return v; }

    // FIFO / command assembly
    uint32_t cmdWord_ = 0; int cmdLeft_ = 0; int curCmd_ = 0; int paramCount_ = 0; uint32_t params_[32] = {};
    int directCmd_ = -1; int directCount_ = 0; uint32_t directParams_[32] = {};
    uint32_t pending_[4] = {}; int pendingN_ = 0;           // remaining packed command bytes

    // matrices
    int mode_ = 0;
    Mat proj_, pos_, vec_, tex_, clip_;
    Mat projStack_, texStack_, posStack_[32], vecStack_[32];
    int stackPtr_ = 0; bool clipDirty_ = true, stackErr_ = false;

    // current vertex state
    int32_t vx_ = 0, vy_ = 0, vz_ = 0;
    int cr_ = 31, cg_ = 31, cb_ = 31;
    int32_t ts_ = 0, tt_ = 0;
    int32_t nx_ = 0, ny_ = 0, nz_ = 0;   // last normal, 1.12 (for texcoord transform mode 2)
    uint32_t polyAttr_ = 0, latchedAttr_ = 0, texParam_ = 0, pltt_ = 0;
    int vpx0_ = 0, vpy0_ = 0, vpx1_ = 255, vpy1_ = 191;
    int32_t lightDir_[4][3] = {}; int lightCol_[4][3] = {};
    int dif_[3] = {0, 0, 0}, amb_[3] = {0, 0, 0}, spe_[3] = {0, 0, 0}, emi_[3] = {0, 0, 0};
    bool useShin_ = false; uint8_t shin_[128] = {};
    int shinCount_ = 0;

    // polygon assembly
    int vtype_ = 0; bool inBegin_ = false;
    std::vector<Vtx> vbuf_;
    int stripCount_ = 0;
    std::vector<Poly> polys_, pendingPolys_;
    bool swapPending_ = false, manualSort_ = false, wBuffer_ = false;

    // statistics (diagnostics)
    mutable uint32_t vramMiss_ = 0, palMiss_ = 0;   // texel fetches from unmapped VRAM / palette slots
    uint32_t statIdOpaque_[64] = {}, statIdShadow_[64] = {}, statShadowAlpha_[32] = {}, statDrawOrder_[3] = {};   // last render
    uint32_t statFmt_[8] = {}, statMode_[4] = {}, statTrans_ = 0, statLit_ = 0, statStatePolys_ = 0;   // last render
    uint32_t cmdCount_[0x80] = {}, unknownCmds_ = 0, swaps_ = 0, renders_ = 0, lastPolys_ = 0, vertsSubmitted_ = 0;

    // results
    uint32_t gxstat_ = 0; bool boxResult_ = false; uint32_t fifoWords_ = 0; double renderMsTotal_ = 0;
    int32_t posResult_[4] = {}, vecResult_[3] = {};

    // frame buffers
    struct Pixel { int32_t depth; uint8_t r, g, b, a, id, tid, fog, opaque, trans, stencil; };
    std::vector<Pixel> px_;
    std::vector<uint32_t> out_;
};

} // namespace dsemu
