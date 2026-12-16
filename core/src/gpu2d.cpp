#include "gpu2d.h"
#include <algorithm>
#include <cstring>

namespace dsemu {

namespace {

inline uint16_t rd16(const uint8_t* p) { uint16_t v; std::memcpy(&v, p, 2); return v; }
inline int32_t signExt28(uint32_t v) { return (int32_t)(v << 4) >> 4; }

inline uint32_t toRgba(uint16_t c) {
    uint32_t r = c & 31, g = (c >> 5) & 31, b = (c >> 10) & 31;
    r = (r << 3) | (r >> 2); g = (g << 3) | (g >> 2); b = (b << 3) | (b >> 2);
    return 0xFF000000u | (b << 16) | (g << 8) | r;
}

inline uint16_t blend555(uint16_t a, uint16_t b, int eva, int evb) {
    int r = std::min(31, (((a & 31) * eva) + ((b & 31) * evb)) >> 4);
    int g = std::min(31, ((((a >> 5) & 31) * eva) + (((b >> 5) & 31) * evb)) >> 4);
    int bl = std::min(31, ((((a >> 10) & 31) * eva) + (((b >> 10) & 31) * evb)) >> 4);
    return (uint16_t)(r | (g << 5) | (bl << 10));
}
inline uint16_t brighten555(uint16_t c, int evy) {
    int r = c & 31, g = (c >> 5) & 31, b = (c >> 10) & 31;
    r += ((31 - r) * evy) >> 4; g += ((31 - g) * evy) >> 4; b += ((31 - b) * evy) >> 4;
    return (uint16_t)(r | (g << 5) | (b << 10));
}
inline uint16_t darken555(uint16_t c, int evy) {
    int r = c & 31, g = (c >> 5) & 31, b = (c >> 10) & 31;
    r -= (r * evy) >> 4; g -= (g * evy) >> 4; b -= (b * evy) >> 4;
    return (uint16_t)(r | (g << 5) | (b << 10));
}

void mosaicH(uint32_t* line, int h) {
    if (h <= 1) return;
    for (int x = 0; x < 256; x++) line[x] = line[x - x % h];
}

// BG type per mode: T text, A affine, E extended affine, L large bitmap, D 3D, - none
const char* const kBgKinds[8] = {"TTTT", "TTTA", "TTAA", "TTTE", "TTAE", "TTEE", "D-L-", "----"};

const uint8_t kObjW[3][4] = {{8, 16, 32, 64}, {16, 32, 32, 64}, {8, 8, 16, 32}};
const uint8_t kObjH[3][4] = {{8, 16, 32, 64}, {8, 8, 16, 32}, {16, 32, 32, 64}};

}  // namespace

Gpu2D::Gpu2D(NdsMemory& m) : m_(m) {
    for (auto& f : fb_) f.assign(256 * 192, 0xFF000000u);
    startFrame();
}

void Gpu2D::latchRef(int eng, int bg) {
    int b = bg - 2;
    if (b < 0 || b > 1) return;
    ref_[eng][b][0] = signExt28(r32(eng, 0x28 + 0x10 * b));
    ref_[eng][b][1] = signExt28(r32(eng, 0x2C + 0x10 * b));
}

void Gpu2D::startFrame() {
    capActive_ = (r32(0, 0x64) >> 31) != 0;
    for (int e = 0; e < 2; e++) { latchRef(e, 2); latchRef(e, 3); }
}

void Gpu2D::renderLine(int y) {
    for (int eng = 0; eng < 2; eng++) renderEngine(eng, y);
}

// ===================================================================== per-engine frame logic
void Gpu2D::renderEngine(int eng, int y) {
    uint32_t* out = &fb_[eng][y * 256];
    uint32_t dispcnt = r32(eng, 0);
    uint16_t pow = r16(0, 0x304);
    bool powered = (pow & 1) && (pow & (eng == 0 ? 0x0002 : 0x0200));

    if (!powered) {
        std::fill(out, out + 256, 0xFF000000u);
        return;
    }
    int mode = eng == 0 ? (dispcnt >> 16) & 3 : (dispcnt >> 16) & 1;
    const bool forcedBlank = (dispcnt & 0x80) != 0;
    if (forcedBlank) {
        std::fill(out, out + 256, 0xFFFFFFFFu);   // forced blank
    } else {
        switch (mode) {
        case 0: std::fill(out, out + 256, 0xFFFFFFFFu); break;
        case 1: renderGraphics(eng, y, dispcnt, out); break;
        case 2: {  // VRAM display: raw 15-bit bitmap straight from a bank
            const uint8_t* d = m_.vram.bankData((dispcnt >> 18) & 3) + y * 512;
            for (int x = 0; x < 256; x++) out[x] = toRgba(rd16(d + x * 2) & 0x7FFF);
            break;
        }
        default: std::fill(out, out + 256, 0xFF000000u); break;   // main-memory display: TODO
        }
    }

    if (eng == 0 && capActive_) {
        // Capture source A is the freshly rendered graphics screen (BGs + OBJ + 3D) no matter what is being *displayed*.
        // Games show last frame's capture with VRAM display (mode 2) while capturing the new one; feeding the displayed
        // bitmap back in would smear stale VRAM over the result (Pokemon Black 2 title screen).
        uint32_t gfx[256];
        const uint32_t* srcA = out;
        if (forcedBlank || mode != 1) { renderGraphics(0, y, dispcnt, gfx); srcA = gfx; }
        captureLine(y, srcA, dispcnt);   // sees the output before master brightness
    }

    // Master brightness
    uint16_t mb = r16(eng, 0x6C);
    int f = std::min(16, mb & 31), bm = (mb >> 14) & 3;
    if (f && (bm == 1 || bm == 2)) {
        for (int x = 0; x < 256; x++) {
            uint32_t c = out[x], res = 0xFF000000u;
            for (int sh = 0; sh < 24; sh += 8) {
                int v = (c >> sh) & 255;
                v = bm == 1 ? v + (((255 - v) * f) >> 4) : v - ((v * f) >> 4);
                res |= (uint32_t)v << sh;
            }
            out[x] = res;
        }
    }

    // Affine reference points advance every scanline
    for (int b = 0; b < 2; b++) {
        ref_[eng][b][0] += (int16_t)r16(eng, 0x22 + 0x10 * b);
        ref_[eng][b][1] += (int16_t)r16(eng, 0x26 + 0x10 * b);
    }
}

void Gpu2D::renderGraphics(int eng, int y, uint32_t dispcnt, uint32_t* out) {
    Line L;
    std::memset(&L, 0, sizeof L);
    uint16_t mosaic = r16(eng, 0x4C);
    mosH_ = (mosaic & 15) + 1;
    mosV_ = ((mosaic >> 4) & 15) + 1;

    int mode = dispcnt & 7;
    const char* kinds = (eng == 1 && mode == 6) ? kBgKinds[7] : kBgKinds[mode];
    for (int bg = 0; bg < 4; bg++) {
        if (!(dispcnt & (0x100u << bg))) continue;
        char k = kinds[bg];
        uint16_t cnt = r16(eng, 0x08 + 2 * bg);
        if (k == 'T') {
            if (bg == 0 && eng == 0 && (dispcnt & 8)) { render3d(y, L.bg[0]); continue; }   // BG0 shows the 3D engine's image
            renderText(eng, bg, y, dispcnt, L.bg[bg]);
        } else if (k == 'D') { if (eng == 0) render3d(y, L.bg[0]); continue; }
        else if (k == 'A') renderAffine(eng, bg, y, dispcnt, L.bg[bg], 0);
        else if (k == 'E') renderAffine(eng, bg, y, dispcnt, L.bg[bg], (cnt & 0x80) ? ((cnt & 4) ? 3 : 2) : 1);
        else if (k == 'L') renderAffine(eng, bg, y, dispcnt, L.bg[bg], 4);
        else continue;
        if (cnt & 0x40) mosaicH(L.bg[bg], mosH_);
    }
    if (dispcnt & 0x1000) renderObj(eng, y, dispcnt, L);
    compose(eng, y, dispcnt, L, out);
}

// ===================================================================== display capture
// DISPCAPCNT (engine A only): copy or blend the engine's output (or the 3D image) with a VRAM bitmap into a VRAM bank.
void Gpu2D::captureLine(int y, const uint32_t* out, uint32_t dispcnt) {
    uint32_t cap = r32(0, 0x64);
    static const int kW[4] = {128, 256, 256, 256}, kH[4] = {128, 64, 128, 192};
    int size = (cap >> 20) & 3, w = kW[size], h = kH[size];
    if (y >= h) return;
    int eva = std::min(16, (int)(cap & 31)), evb = std::min(16, (int)((cap >> 8) & 31));
    int srcSel = (cap >> 29) & 3;
    uint32_t wOff = ((cap >> 18) & 3) * 0x8000u, rOff = ((cap >> 26) & 3) * 0x8000u;
    if (((dispcnt >> 16) & 3) == 2) rOff = 0;                       // in VRAM display mode the read offset is fixed
    uint8_t* dst = m_.vram.bankMut((cap >> 16) & 3);
    const uint8_t* srcB = m_.vram.bankData((dispcnt >> 18) & 3);
    for (int x = 0; x < w; x++) {
        uint16_t a = 0, b = 0;
        if (cap & (1u << 24)) { uint32_t v = src3d_ ? src3d_[y * 256 + x] : 0; a = (v >> 31) ? (uint16_t)((v & 0x7FFF) | 0x8000) : 0; }
        else { uint32_t c = out[x]; a = (uint16_t)(((c & 0xFF) >> 3) | ((((c >> 8) & 0xFF) >> 3) << 5) | ((((c >> 16) & 0xFF) >> 3) << 10) | 0x8000); }
        if (!(cap & (1u << 25))) b = rd16(srcB + ((rOff + (uint32_t)(y * w + x) * 2) & 0x1FFFF));
        uint16_t px;
        if (srcSel == 0) px = a;
        else if (srcSel == 1) px = b;
        else {
            int r = std::min(31, (((a & 31) * eva) + ((b & 31) * evb)) >> 4);
            int g = std::min(31, ((((a >> 5) & 31) * eva) + (((b >> 5) & 31) * evb)) >> 4);
            int bl = std::min(31, ((((a >> 10) & 31) * eva) + (((b >> 10) & 31) * evb)) >> 4);
            px = (uint16_t)(r | (g << 5) | (bl << 10) | 0x8000);
        }
        std::memcpy(dst + ((wOff + (uint32_t)(y * w + x) * 2) & 0x1FFFF), &px, 2);
    }
    if (y == h - 1) { m_.io9[0x67] &= 0x7F; capActive_ = false; }   // capture finished: the enable bit clears itself
}

// ===================================================================== 3D layer
void Gpu2D::render3d(int y, uint32_t* line) {
    if (!src3d_) return;
    int hofs = r16(0, 0x10) & 0x1FF;
    for (int x = 0; x < 256; x++) {
        int sx = (x + hofs) & 0x1FF;
        if (sx >= 256) continue;
        uint32_t v = src3d_[y * 256 + sx];
        if (!(v >> 31)) continue;
        line[x] = 0x80000000u | (v & 0x7FFF) | (v & 0x1F0000) | (1u << 24);   // keeps the 3D pixel's own alpha
    }
}

// ===================================================================== backgrounds
void Gpu2D::renderText(int eng, int bg, int y, uint32_t dispcnt, uint32_t* line) {
    uint16_t cnt = r16(eng, 0x08 + 2 * bg);
    const Vram::Region R = eng == 0 ? Vram::BgA : Vram::BgB;
    uint32_t charBase = ((cnt >> 2) & 0xF) * 0x4000, scrBase = ((cnt >> 8) & 0x1F) * 0x800;
    if (eng == 0) { charBase += ((dispcnt >> 24) & 7) * 0x10000; scrBase += ((dispcnt >> 27) & 7) * 0x10000; }
    bool c256 = cnt & 0x80;
    int size = (cnt >> 14) & 3;
    int hofs = r16(eng, 0x10 + 4 * bg) & 0x1FF, vofs = r16(eng, 0x12 + 4 * bg) & 0x1FF;
    int ysrc = (cnt & 0x40) ? y - y % mosV_ : y;
    int sy = (ysrc + vofs) & ((size & 2) ? 511 : 255);
    const uint8_t* pal = &m_.palette[eng * 0x400];
    const uint8_t* ext = nullptr;
    bool extOn = c256 && (dispcnt & (1u << 30));
    if (extOn) { int slot = bg; if (bg < 2 && (cnt & 0x2000)) slot += 2; ext = m_.vram.bgExtPal(eng, slot); }
    int wmask = (size & 1) ? 511 : 255;

    int lastTx = -1; uint32_t entry = 0;
    for (int x = 0; x < 256; x++) {
        int sx = (x + hofs) & wmask;
        int tx = sx >> 3;
        if (tx != lastTx) {
            lastTx = tx;
            uint32_t a = scrBase + ((sy >> 3) & 31) * 64 + (tx & 31) * 2;
            if (sx >= 256) a += 0x800;
            if (sy >= 256) a += (size == 3 ? 0x1000 : 0x800);
            entry = m_.vram.engineRead(R, a, 2);
        }
        int tile = entry & 0x3FF, px = sx & 7, py = sy & 7;
        if (entry & 0x400) px = 7 - px;
        if (entry & 0x800) py = 7 - py;
        uint32_t color;
        if (c256) {
            uint32_t idx = m_.vram.engineRead(R, charBase + tile * 64 + py * 8 + px, 1);
            if (!idx) continue;
            if (extOn) { if (!ext) continue; color = rd16(ext + ((entry >> 12) * 256 + idx) * 2); }
            else color = rd16(pal + idx * 2);
        } else {
            uint32_t b = m_.vram.engineRead(R, charBase + tile * 32 + py * 4 + (px >> 1), 1);
            uint32_t idx = (px & 1) ? b >> 4 : b & 15;
            if (!idx) continue;
            color = rd16(pal + ((entry >> 12) * 16 + idx) * 2);
        }
        line[x] = 0x80000000u | (color & 0x7FFF);
    }
}

// type: 0 affine (8-bit map), 1 extended tilemap, 2 extended 256-color bitmap, 3 direct-color bitmap, 4 large bitmap
void Gpu2D::renderAffine(int eng, int bg, int y, uint32_t dispcnt, uint32_t* line, int type) {
    int b = bg - 2;
    if (b < 0) return;
    uint16_t cnt = r16(eng, 0x08 + 2 * bg);
    const Vram::Region R = eng == 0 ? Vram::BgA : Vram::BgB;
    int32_t pa = (int16_t)r16(eng, 0x20 + 0x10 * b), pb = (int16_t)r16(eng, 0x22 + 0x10 * b);
    int32_t pc = (int16_t)r16(eng, 0x24 + 0x10 * b), pd = (int16_t)r16(eng, 0x26 + 0x10 * b);
    int32_t rx = ref_[eng][b][0], ry = ref_[eng][b][1];
    if (cnt & 0x40) { int dy = (y - y % mosV_) - y; rx += pb * dy; ry += pd * dy; }

    int size = (cnt >> 14) & 3, w, h;
    static const int bw[4] = {128, 256, 512, 512}, bh[4] = {128, 256, 256, 512};
    switch (type) {
        case 0: case 1: w = h = 128 << size; break;
        case 2: case 3: w = bw[size]; h = bh[size]; break;
        default: if (size & 1) { w = 1024; h = 512; } else { w = 512; h = 1024; } break;
    }
    uint32_t charBase = ((cnt >> 2) & 0xF) * 0x4000, scrBase = ((cnt >> 8) & 0x1F) * 0x800;
    uint32_t bmpBase = ((cnt >> 8) & 0x1F) * 0x4000;
    if (eng == 0) {
        charBase += ((dispcnt >> 24) & 7) * 0x10000;
        scrBase += ((dispcnt >> 27) & 7) * 0x10000;
        bmpBase += ((dispcnt >> 27) & 7) * 0x10000;
    }
    if (type == 4) bmpBase = 0;
    bool wrap = cnt & 0x2000;
    const uint8_t* pal = &m_.palette[eng * 0x400];
    const uint8_t* ext = nullptr;
    bool extOn = (dispcnt & (1u << 30)) != 0;
    if (type == 1 && extOn) ext = m_.vram.bgExtPal(eng, bg);

    for (int x = 0; x < 256; x++, rx += pa, ry += pc) {
        int tx = rx >> 8, ty = ry >> 8;
        if (wrap) { tx &= w - 1; ty &= h - 1; }
        else if (tx < 0 || ty < 0 || tx >= w || ty >= h) continue;
        uint32_t color;
        switch (type) {
        case 0: {
            uint32_t tile = m_.vram.engineRead(R, scrBase + (ty >> 3) * (w >> 3) + (tx >> 3), 1);
            uint32_t idx = m_.vram.engineRead(R, charBase + tile * 64 + (ty & 7) * 8 + (tx & 7), 1);
            if (!idx) continue;
            color = rd16(pal + idx * 2);
            break;
        }
        case 1: {
            uint32_t e = m_.vram.engineRead(R, scrBase + ((ty >> 3) * (w >> 3) + (tx >> 3)) * 2, 2);
            int px = tx & 7, py = ty & 7;
            if (e & 0x400) px = 7 - px;
            if (e & 0x800) py = 7 - py;
            uint32_t idx = m_.vram.engineRead(R, charBase + (e & 0x3FF) * 64 + py * 8 + px, 1);
            if (!idx) continue;
            if (extOn) { if (!ext) continue; color = rd16(ext + ((e >> 12) * 256 + idx) * 2); }
            else color = rd16(pal + idx * 2);
            break;
        }
        case 2: case 4: {
            uint32_t idx = m_.vram.engineRead(R, bmpBase + (uint32_t)ty * w + tx, 1);
            if (!idx) continue;
            color = rd16(pal + idx * 2);
            break;
        }
        default: {
            uint32_t v = m_.vram.engineRead(R, bmpBase + ((uint32_t)ty * w + tx) * 2, 2);
            if (!(v & 0x8000)) continue;
            color = v;
            break;
        }
        }
        line[x] = 0x80000000u | (color & 0x7FFF);
    }
}

// ===================================================================== sprites
void Gpu2D::renderObj(int eng, int y, uint32_t dispcnt, Line& L) {
    const uint8_t* oam = &m_.oam[eng * 0x400];
    const Vram::Region R = eng == 0 ? Vram::ObjA : Vram::ObjB;
    const uint8_t* pal = &m_.palette[eng * 0x400 + 0x200];
    const uint8_t* ext = (dispcnt & (1u << 31)) ? m_.vram.objExtPal(eng) : nullptr;
    bool tile1D = dispcnt & 0x10;
    int boundary = (dispcnt >> 20) & 3;
    bool bmp1D = dispcnt & 0x40;
    int bmpStride = (dispcnt & 0x20) ? 256 : 128;
    int bmpBoundary = (dispcnt >> 22) & 1;

    for (int i = 0; i < 128; i++) {
        uint16_t a0 = rd16(oam + i * 8), a1 = rd16(oam + i * 8 + 2), a2 = rd16(oam + i * 8 + 4);
        bool rot = a0 & 0x100;
        if (!rot && (a0 & 0x200)) continue;   // hidden
        int shape = (a0 >> 14) & 3, sz = (a1 >> 14) & 3;
        if (shape == 3) continue;
        int w = kObjW[shape][sz], h = kObjH[shape][sz];
        bool dbl = rot && (a0 & 0x200);
        int bwid = dbl ? w * 2 : w, bhgt = dbl ? h * 2 : h;
        int dy = (y - (a0 & 0xFF)) & 0xFF;
        if (dy >= bhgt) continue;
        int sx = a1 & 0x1FF; if (sx >= 256) sx -= 512;
        int mode = (a0 >> 10) & 3, prio = (a2 >> 10) & 3;
        bool c256 = a0 & 0x2000;
        int tileNum = a2 & 0x3FF, palNum = a2 >> 12;
        int32_t pa = 0, pb = 0, pc = 0, pd = 0;
        if (rot) {
            const uint8_t* g = oam + ((a1 >> 9) & 31) * 32;
            pa = (int16_t)rd16(g + 6); pb = (int16_t)rd16(g + 14); pc = (int16_t)rd16(g + 22); pd = (int16_t)rd16(g + 30);
        }
        for (int px = 0; px < bwid; px++) {
            int x = sx + px;
            if (x < 0 || x >= 256) continue;
            int tx, ty;
            if (rot) {
                int cx = px - bwid / 2, cy = dy - bhgt / 2;
                tx = ((pa * cx + pb * cy) >> 8) + w / 2;
                ty = ((pc * cx + pd * cy) >> 8) + h / 2;
                if (tx < 0 || tx >= w || ty < 0 || ty >= h) continue;
            } else {
                tx = px; ty = dy;
                if (a1 & 0x1000) tx = w - 1 - tx;
                if (a1 & 0x2000) ty = h - 1 - ty;
            }
            uint32_t color;
            if (mode == 3) {   // bitmap OBJ (direct color)
                uint32_t addr;
                if (bmp1D) addr = ((uint32_t)tileNum << (7 + bmpBoundary)) + (ty * w + tx) * 2;
                else {
                    int perRow = bmpStride / 8;
                    addr = (((tileNum / perRow) * 8 + ty) * bmpStride + (tileNum % perRow) * 8 + tx) * 2;
                }
                uint32_t v = m_.vram.engineRead(R, addr, 2);
                if (!(v & 0x8000)) continue;
                color = v & 0x7FFF;
            } else {
                int tX = tx >> 3, tY = ty >> 3, inX = tx & 7, inY = ty & 7;
                uint32_t addr;
                if (tile1D) addr = ((uint32_t)tileNum << (5 + boundary)) + (tY * (w >> 3) + tX) * (c256 ? 64 : 32);
                else addr = (uint32_t)tileNum * 32 + tY * 1024 + tX * (c256 ? 64 : 32);
                uint32_t idx;
                if (c256) idx = m_.vram.engineRead(R, addr + inY * 8 + inX, 1);
                else { uint32_t b = m_.vram.engineRead(R, addr + inY * 4 + (inX >> 1), 1); idx = (inX & 1) ? b >> 4 : b & 15; }
                if (!idx) continue;
                if (c256) {
                    if (ext) color = rd16(ext + (palNum * 256 + idx) * 2);
                    else if ((dispcnt & (1u << 31))) continue;   // ext palettes enabled but nothing mapped
                    else color = rd16(pal + idx * 2);
                } else color = rd16(pal + (palNum * 16 + idx) * 2);
            }
            if (mode == 2) { L.objWin[x] = 1; continue; }
            uint32_t cur = L.obj[x];
            if (cur && (int)((cur >> 16) & 3) <= prio) continue;   // earlier sprite wins ties
            L.obj[x] = 0x80000000u | (color & 0x7FFF) | ((uint32_t)prio << 16) | (mode == 1 ? (1u << 20) : 0);
        }
    }
}

// ===================================================================== compositing
void Gpu2D::compose(int eng, int y, uint32_t dispcnt, const Line& L, uint32_t* out) {
    const uint8_t* pal = &m_.palette[eng * 0x400];
    uint16_t backdrop = rd16(pal) & 0x7FFF;
    uint16_t bldcnt = r16(eng, 0x50), bldalpha = r16(eng, 0x52), bldy = r16(eng, 0x54);
    int bmode = (bldcnt >> 6) & 3;
    int eva = std::min(16, bldalpha & 31), evb = std::min(16, (bldalpha >> 8) & 31), evy = std::min(16, bldy & 31);
    uint16_t t1 = bldcnt & 0x3F, t2 = (bldcnt >> 8) & 0x3F;
    int prio[4];
    for (int b = 0; b < 4; b++) prio[b] = r16(eng, 0x08 + 2 * b) & 3;

    bool win0 = dispcnt & 0x2000, win1 = dispcnt & 0x4000, winObj = dispcnt & 0x8000;
    bool anyWin = win0 || win1 || winObj;
    int x1[2] = {0, 0}, x2[2] = {0, 0};
    bool inY[2] = {false, false};
    uint16_t winin = r16(eng, 0x48), winout = r16(eng, 0x4A);
    for (int w = 0; w < 2; w++) {
        uint16_t hreg = r16(eng, 0x40 + 2 * w), vreg = r16(eng, 0x44 + 2 * w);
        x1[w] = hreg >> 8; x2[w] = hreg & 0xFF; if (x1[w] > x2[w]) x2[w] = 256;
        int y1 = vreg >> 8, y2 = vreg & 0xFF; if (y1 > y2) y2 = 256;
        inY[w] = y >= y1 && y < y2;
    }

    for (int x = 0; x < 256; x++) {
        uint8_t wf = 0x3F;
        if (anyWin) {
            if (win0 && inY[0] && x >= x1[0] && x < x2[0]) wf = winin & 0x3F;
            else if (win1 && inY[1] && x >= x1[1] && x < x2[1]) wf = (winin >> 8) & 0x3F;
            else if (winObj && L.objWin[x]) wf = (winout >> 8) & 0x3F;
            else wf = winout & 0x3F;
        }

        int id[2] = {5, 5};
        uint16_t col[2] = {backdrop, backdrop};
        bool semi = false;
        int found = 0;
        for (int p = 0; p < 4 && found < 2; p++) {
            if ((wf & 0x10) && (dispcnt & 0x1000)) {
                uint32_t o = L.obj[x];
                if (o && (int)((o >> 16) & 3) == p) {
                    id[found] = 4; col[found] = o & 0x7FFF;
                    if (found == 0) semi = (o >> 20) & 1;
                    found++;
                }
            }
            for (int b = 0; b < 4 && found < 2; b++) {
                if ((wf >> b & 1) && prio[b] == p && L.bg[b][x]) { id[found] = b; col[found] = L.bg[b][x] & 0x7FFF; found++; }
            }
        }

        uint16_t c = col[0];
        const bool is3d = id[0] == 0 && (L.bg[0][x] & (1u << 24));
        const bool dst2nd = (t2 >> id[1]) & 1;
        if (is3d && dst2nd) {
            // The 3D layer has a hardware rule of its own: whenever the pixel underneath is a second target, the 3D pixel
            // blends using its own polygon alpha (not BLDALPHA's EVA/EVB), whatever BLDCNT's effect or the window says.
            // Applying EVA/EVB on top (as a normal first-target blend) washed 3D models out in NSMB and Mario Kart DS.
            int a = (L.bg[0][x] >> 16) & 31;
            if (a < 31) {
                auto mix = [&](int sh) { int p = (col[0] >> sh) & 31, q = (col[1] >> sh) & 31; return ((p * (a + 1) + q * (31 - a)) >> 5) << sh; };
                c = (uint16_t)(mix(0) | mix(5) | mix(10));
            }
        } else if (wf & 0x20) {
            bool second2 = dst2nd;
            if (id[0] == 4 && semi && second2) c = blend555(col[0], col[1], eva, evb);
            else if (bmode == 1) { if (!is3d && ((t1 >> id[0]) & 1) && second2) c = blend555(col[0], col[1], eva, evb); }
            else if (bmode == 2) { if ((t1 >> id[0]) & 1) c = brighten555(col[0], evy); }
            else if (bmode == 3) { if ((t1 >> id[0]) & 1) c = darken555(col[0], evy); }
        }
        out[x] = toRgba(c);
    }
}

} // namespace dsemu
