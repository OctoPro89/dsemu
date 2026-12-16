#include "gpu3d.h"
#include "dsemu/diag.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <chrono>

namespace dsemu {

namespace {

const int8_t kParams[0x80] = {
    /*00*/ 0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    /*10*/ 1, 0, 1, 1, 1, 0, 16, 12, 16, 12, 9, 3, 3, -1, -1, -1,
    /*20*/ 1, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, -1, -1, -1, -1,
    /*30*/ 1, 1, 1, 1, 32, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    /*40*/ 1, 0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    /*50*/ 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    /*60*/ 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    /*70*/ 3, 2, 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
};

inline int32_t sext10(uint32_t v) { return (int32_t)(v << 22) >> 22; }
inline int expand6(int c5) { return c5 ? (c5 << 1) + 1 : 0; }

}  // namespace

// ===================================================================== matrices
static void setIdentity(int32_t* m) { for (int i = 0; i < 16; i++) m[i] = (i % 5 == 0) ? 0x1000 : 0; }
static void matMul(const int32_t* a, const int32_t* b, int32_t* r) {   // r = a * b (row-vector convention), 20.12
    int32_t t[16];
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) {
        int64_t s = 0;
        for (int k = 0; k < 4; k++) s += (int64_t)a[i * 4 + k] * b[k * 4 + j];
        t[i * 4 + j] = (int32_t)(s >> 12);
    }
    std::memcpy(r, t, sizeof t);
}

Gpu3D::Gpu3D(NdsMemory& m) : m_(m), px_(256 * 192), out_(256 * 192, 0) {
    setIdentity(proj_.m); setIdentity(pos_.m); setIdentity(vec_.m); setIdentity(tex_.m); setIdentity(clip_.m);
    projStack_ = proj_; texStack_ = tex_;
    for (int i = 0; i < 32; i++) { posStack_[i] = pos_; vecStack_[i] = vec_; }
    pendingN_ = 4;
    gxstat_ = 0;
}

const Gpu3D::Mat& Gpu3D::clipMatrix() {
    if (clipDirty_) { matMul(pos_.m, proj_.m, clip_.m); clipDirty_ = false; }
    return clip_;
}

void Gpu3D::mtxApply(const Mat& m, bool pos, bool vec) {
    switch (mode_) {
        case 0: matMul(m.m, proj_.m, proj_.m); break;
        case 1: matMul(m.m, pos_.m, pos_.m); break;
        case 2: if (pos) matMul(m.m, pos_.m, pos_.m); if (vec) matMul(m.m, vec_.m, vec_.m); break;
        default: matMul(m.m, tex_.m, tex_.m); break;
    }
    clipDirty_ = true;
}

// ===================================================================== command FIFO
void Gpu3D::writePort(uint32_t off, uint32_t v) {
    if (fifoWords_ < (1u << 20)) fifoWords_++;
    if (off < 0x440) { pushWord(v); return; }
    int cmd = (int)((off - 0x400) >> 2);
    if (cmd >= 0x80 || kParams[cmd] < 0) return;
    int n = kParams[cmd];
    if (n == 0) { exec(cmd, nullptr); return; }
    if (directCmd_ != cmd) { directCmd_ = cmd; directCount_ = 0; }
    directParams_[directCount_++] = v;
    if (directCount_ == n) { exec(cmd, directParams_); directCmd_ = -1; directCount_ = 0; }
}

void Gpu3D::pushWord(uint32_t v) {
    // Waiting for parameters of a packed command?
    if (paramCount_ > 0 && cmdLeft_ < paramCount_) {
        params_[cmdLeft_++] = v;
        if (cmdLeft_ < paramCount_) return;
        int c = curCmd_; paramCount_ = 0; cmdLeft_ = 0;
        exec(c, params_);
    } else {
        for (int i = 0; i < 4; i++) pending_[i] = (v >> (8 * i)) & 0xFF;
        pendingN_ = 0;
    }
    // Run queued command bytes until one needs parameters
    while (pendingN_ < 4) {
        int c = (int)pending_[pendingN_++];
        if (c >= 0x80 || kParams[c] < 0) continue;
        if (kParams[c] == 0) { exec(c, nullptr); continue; }
        curCmd_ = c; paramCount_ = kParams[c]; cmdLeft_ = 0;
        return;
    }
}

void Gpu3D::exec(int cmd, const uint32_t* p) {
    Mat t;
#if DSEMU_DIAG
    if (cmd >= 0 && cmd < 0x80) cmdCount_[cmd]++;
#endif
    if (cmd >= 0x23 && cmd <= 0x28) vertsSubmitted_++;
    switch (cmd) {
    case 0x00: break;
    case 0x10: mode_ = p[0] & 3; break;
    case 0x11:   // MTX_PUSH
        if (mode_ == 0) projStack_ = proj_;
        else if (mode_ == 3) texStack_ = tex_;
        else { if (stackPtr_ < 31) { posStack_[stackPtr_] = pos_; vecStack_[stackPtr_] = vec_; } else stackErr_ = true; stackPtr_ = std::min(stackPtr_ + 1, 31); }
        break;
    case 0x12: {   // MTX_POP
        if (mode_ == 0) { proj_ = projStack_; clipDirty_ = true; }
        else if (mode_ == 3) tex_ = texStack_;
        else {
            int n = (int)(p[0] & 0x3F); if (n & 0x20) n -= 64;
            int np = stackPtr_ - n;
            if (np < 0 || np > 30) { stackErr_ = true; break; }
            stackPtr_ = np; pos_ = posStack_[np]; vec_ = vecStack_[np]; clipDirty_ = true;
        }
        break;
    }
    case 0x13: {   // MTX_STORE
        if (mode_ == 0) projStack_ = proj_;
        else if (mode_ == 3) texStack_ = tex_;
        else { int a = p[0] & 0x1F; if (a < 31) { posStack_[a] = pos_; vecStack_[a] = vec_; } else stackErr_ = true; }
        break;
    }
    case 0x14: {   // MTX_RESTORE
        if (mode_ == 0) { proj_ = projStack_; }
        else if (mode_ == 3) tex_ = texStack_;
        else { int a = p[0] & 0x1F; if (a < 31) { pos_ = posStack_[a]; vec_ = vecStack_[a]; } else stackErr_ = true; }
        clipDirty_ = true;
        break;
    }
    case 0x15: case 0x16: case 0x17: {   // IDENTITY / LOAD_4x4 / LOAD_4x3
        if (cmd == 0x15) setIdentity(t.m);
        else if (cmd == 0x16) for (int i = 0; i < 16; i++) t.m[i] = (int32_t)p[i];
        else { setIdentity(t.m); for (int r = 0; r < 4; r++) for (int c = 0; c < 3; c++) t.m[r * 4 + c] = (int32_t)p[r * 3 + c]; }
        if (mode_ == 0) proj_ = t; else if (mode_ == 1) pos_ = t; else if (mode_ == 3) tex_ = t; else { pos_ = t; vec_ = t; }
        clipDirty_ = true;
        break;
    }
    case 0x18: case 0x19: case 0x1A: {   // MULT_4x4 / 4x3 / 3x3
        if (cmd == 0x18) for (int i = 0; i < 16; i++) t.m[i] = (int32_t)p[i];
        else if (cmd == 0x19) { setIdentity(t.m); for (int r = 0; r < 4; r++) for (int c = 0; c < 3; c++) t.m[r * 4 + c] = (int32_t)p[r * 3 + c]; }
        else { setIdentity(t.m); for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) t.m[r * 4 + c] = (int32_t)p[r * 3 + c]; }
        mtxApply(t, true, true);
        break;
    }
    case 0x1B: setIdentity(t.m); t.m[0] = (int32_t)p[0]; t.m[5] = (int32_t)p[1]; t.m[10] = (int32_t)p[2]; mtxApply(t, true, false); break;
    case 0x1C: setIdentity(t.m); t.m[12] = (int32_t)p[0]; t.m[13] = (int32_t)p[1]; t.m[14] = (int32_t)p[2]; mtxApply(t, true, true); break;

    case 0x20: cr_ = p[0] & 31; cg_ = (p[0] >> 5) & 31; cb_ = (p[0] >> 10) & 31; break;
    case 0x21: nx_ = sext10(p[0] & 0x3FF) * 8; ny_ = sext10((p[0] >> 10) & 0x3FF) * 8; nz_ = sext10((p[0] >> 20) & 0x3FF) * 8;
        lighting(sext10(p[0] & 0x3FF), sext10((p[0] >> 10) & 0x3FF), sext10((p[0] >> 20) & 0x3FF)); break;
    case 0x22: ts_ = (int16_t)(p[0] & 0xFFFF); tt_ = (int16_t)(p[0] >> 16); break;
    case 0x23: vx_ = (int16_t)(p[0] & 0xFFFF); vy_ = (int16_t)(p[0] >> 16); vz_ = (int16_t)(p[1] & 0xFFFF); submitVertex(); break;
    case 0x24: vx_ = (int16_t)(sext10(p[0] & 0x3FF) * 64); vy_ = (int16_t)(sext10((p[0] >> 10) & 0x3FF) * 64); vz_ = (int16_t)(sext10((p[0] >> 20) & 0x3FF) * 64); submitVertex(); break;
    case 0x25: vx_ = (int16_t)(p[0] & 0xFFFF); vy_ = (int16_t)(p[0] >> 16); submitVertex(); break;
    case 0x26: vx_ = (int16_t)(p[0] & 0xFFFF); vz_ = (int16_t)(p[0] >> 16); submitVertex(); break;
    case 0x27: vy_ = (int16_t)(p[0] & 0xFFFF); vz_ = (int16_t)(p[0] >> 16); submitVertex(); break;
    case 0x28: vx_ = (int16_t)(vx_ + sext10(p[0] & 0x3FF)); vy_ = (int16_t)(vy_ + sext10((p[0] >> 10) & 0x3FF)); vz_ = (int16_t)(vz_ + sext10((p[0] >> 20) & 0x3FF)); submitVertex(); break;   // raw delta, no scaling (desmume SetCurrentVertexPosition3s10Relative)
    case 0x29: polyAttr_ = p[0]; break;
    case 0x2A: texParam_ = p[0]; break;
    case 0x2B: pltt_ = p[0] & 0x1FFF; break;

    case 0x30:
        for (int i = 0; i < 3; i++) { dif_[i] = (p[0] >> (5 * i)) & 31; amb_[i] = (p[0] >> (16 + 5 * i)) & 31; }
        if (p[0] & 0x8000) { cr_ = dif_[0]; cg_ = dif_[1]; cb_ = dif_[2]; }
        break;
    case 0x31:
        for (int i = 0; i < 3; i++) { spe_[i] = (p[0] >> (5 * i)) & 31; emi_[i] = (p[0] >> (16 + 5 * i)) & 31; }
        useShin_ = p[0] & 0x8000;
        break;
    case 0x32: {   // LIGHT_VECTOR: direction (1.12 after x8) rotated into eye space by the current vector matrix
        int n = (p[0] >> 30) & 3;
        int32_t d[3] = {sext10(p[0] & 0x3FF) * 8, sext10((p[0] >> 10) & 0x3FF) * 8, sext10((p[0] >> 20) & 0x3FF) * 8};
        for (int j = 0; j < 3; j++) {
            int64_t s = 0; for (int i = 0; i < 3; i++) s += (int64_t)d[i] * vec_.m[i * 4 + j];
            lightDir_[n][j] = (int32_t)(s >> 12);
        }
        break;
    }
    case 0x33: { int n = (p[0] >> 30) & 3; for (int i = 0; i < 3; i++) lightCol_[n][i] = (p[0] >> (5 * i)) & 31; break; }
    case 0x34: for (int i = 0; i < 32; i++) for (int k = 0; k < 4; k++) shin_[i * 4 + k] = (uint8_t)(p[i] >> (8 * k)); break;

    case 0x40: vtype_ = p[0] & 3; latchedAttr_ = polyAttr_; inBegin_ = true; vbuf_.clear(); stripCount_ = 0; break;
    case 0x41: inBegin_ = false; break;
    case 0x50:   // SWAP_BUFFERS: the polygons collected so far are rendered at the next VBlank
        pendingPolys_ = std::move(polys_); polys_.clear(); swaps_++;
        manualSort_ = p[0] & 1; wBuffer_ = p[0] & 2; swapPending_ = true;
        break;
    case 0x60: vpx0_ = p[0] & 0xFF; vpy0_ = (p[0] >> 8) & 0xFF; vpx1_ = (p[0] >> 16) & 0xFF; vpy1_ = (p[0] >> 24) & 0xFF; break;
    case 0x70: boxResult_ = boxTest(p); break;
    case 0x71: {
        Vtx v = transform((int16_t)(p[0] & 0xFFFF), (int16_t)(p[0] >> 16), (int16_t)(p[1] & 0xFFFF));
        posResult_[0] = v.x; posResult_[1] = v.y; posResult_[2] = v.z; posResult_[3] = v.w;
        break;
    }
    case 0x72: {
        int32_t d[3] = {sext10(p[0] & 0x3FF) * 8, sext10((p[0] >> 10) & 0x3FF) * 8, sext10((p[0] >> 20) & 0x3FF) * 8};
        for (int j = 0; j < 3; j++) { int64_t s = 0; for (int i = 0; i < 3; i++) s += (int64_t)d[i] * vec_.m[i * 4 + j]; vecResult_[j] = (int32_t)(s >> 12); }
        break;
    }
    default: break;
    }
}

void Gpu3D::writeStatus(uint32_t v) {
    if (v & 0x8000) stackErr_ = false;
    gxstat_ = (gxstat_ & 0x3FFFFFFF) | (v & 0xC0000000);
}

uint32_t Gpu3D::readReg(uint32_t off) const {
    if (off == 0x600) {
        uint32_t s = (boxResult_ ? 2u : 0u) | ((uint32_t)stackPtr_ << 8) | (stackErr_ ? 0x8000u : 0u)
                   | (1u << 25) | (1u << 26)            // FIFO less than half full, empty
                   | (gxstat_ & 0xC0000000u);
        return s;
    }
    if (off == 0x604) return ((uint32_t)std::min<size_t>(polys_.size(), 2048)) | ((uint32_t)std::min<size_t>(polys_.size() * 3, 6144) << 16);
    if (off >= 0x620 && off < 0x630) return (uint32_t)posResult_[(off - 0x620) >> 2];
    if (off >= 0x630 && off < 0x640) { int i = (off - 0x630) >> 2; return i < 3 ? (uint32_t)(int32_t)(int16_t)vecResult_[i] : 0; }
    if (off >= 0x640 && off < 0x680) { Mat c; matMul(pos_.m, proj_.m, c.m); return (uint32_t)c.m[(off - 0x640) >> 2]; }
    if (off >= 0x680 && off < 0x6A4) {
        int i = (off - 0x680) >> 2;   // 3x3 of the vector matrix
        return (uint32_t)vec_.m[(i / 3) * 4 + (i % 3)];
    }
    return 0;
}

// ===================================================================== vertices
static inline int32_t satShift12(int64_t s) {   // desmume ___s32_saturate_shiftdown_accum64_fixed
    const int64_t hi = 0x000007FFFFFFFFFFLL, lo = -0x0000080000000000LL;
    if (s > hi) s = hi; else if (s < lo) s = lo;
    return (int32_t)(s >> 12);
}

Gpu3D::Vtx Gpu3D::transform(int32_t x, int32_t y, int32_t z) {
    // Hardware (and desmume) transform by the position matrix first, then by the projection matrix, saturating after
    // each step. A pre-multiplied clip matrix overflows 20.12 for large model-view translations.
    const int32_t* P = pos_.m; const int32_t* J = proj_.m;
    int64_t v[4] = {x, y, z, 0x1000};
    int32_t mv[4];
    for (int j = 0; j < 4; j++) mv[j] = satShift12(v[0] * P[j] + v[1] * P[4 + j] + v[2] * P[8 + j] + v[3] * P[12 + j]);
    Vtx o;
    int32_t* out[4] = {&o.x, &o.y, &o.z, &o.w};
    for (int j = 0; j < 4; j++)
        *out[j] = satShift12((int64_t)mv[0] * J[j] + (int64_t)mv[1] * J[4 + j] + (int64_t)mv[2] * J[8 + j] + (int64_t)mv[3] * J[12 + j]);
    o.r = cr_; o.g = cg_; o.b = cb_;
    o.s = ts_; o.t = tt_;
    const int32_t* m = tex_.m;
    switch ((texParam_ >> 30) & 3) {
    case 1:   // TexCoord source: [s t 1/16 1/16] * M. In 12.4 raw units the 1/16 terms are just m[8] and m[12] >> 12.
        o.s = (int32_t)(((int64_t)ts_ * m[0] + (int64_t)tt_ * m[4] + (int64_t)m[8] + (int64_t)m[12]) >> 12);
        o.t = (int32_t)(((int64_t)ts_ * m[1] + (int64_t)tt_ * m[5] + (int64_t)m[9] + (int64_t)m[13]) >> 12);
        break;
    case 2:   // Normal source (normal is 1.12)
        o.s = (int32_t)(((int64_t)m[0] * nx_ + (int64_t)m[4] * ny_ + (int64_t)m[8] * nz_ + ((int64_t)ts_ << 24)) >> 24);
        o.t = (int32_t)(((int64_t)m[1] * nx_ + (int64_t)m[5] * ny_ + (int64_t)m[9] * nz_ + ((int64_t)tt_ << 24)) >> 24);
        break;
    case 3:   // Vertex source (raw 16-bit model coordinates)
        o.s = (int32_t)(((int64_t)m[0] * x + (int64_t)m[4] * y + (int64_t)m[8] * z + ((int64_t)ts_ << 24)) >> 24);
        o.t = (int32_t)(((int64_t)m[1] * x + (int64_t)m[5] * y + (int64_t)m[9] * z + ((int64_t)tt_ << 24)) >> 24);
        break;
    default: break;
    }
    return o;
}

void Gpu3D::lighting(int32_t rawNx, int32_t rawNy, int32_t rawNz) {
    // Follows desmume NDSGeometryEngine::SetNormal. Runs for every NORMAL command: with no lights enabled the vertex
    // colour becomes the emission colour.
    uint32_t attr = latchedAttr_;
    int32_t n[3] = {rawNx * 8, rawNy * 8, rawNz * 8}, e[3];
    for (int j = 0; j < 3; j++) { int64_t s = 0; for (int i = 0; i < 3; i++) s += (int64_t)n[i] * vec_.m[i * 4 + j]; e[j] = satShift12(s); }
    auto dot3 = [](const int32_t* a, const int32_t* b) { return (int32_t)(((int64_t)a[0] * b[0] + (int64_t)a[1] * b[1] + (int64_t)a[2] * b[2]) >> 12); };
    int col[3] = {emi_[0], emi_[1], emi_[2]};
    for (int l = 0; l < 4; l++) {
        if (!(attr & (1u << l))) continue;
        const int32_t* L = lightDir_[l];
        int32_t diffuse12 = std::max(0, -dot3(L, e));
        // normalised half vector between the light direction and the line of sight (0,0,-1), negated
        int32_t half[3] = {L[0], L[1], L[2] - 0x1000};
        int32_t hl = ((int32_t)std::sqrt((double)dot3(half, half))) << 6;
        if (hl != 0) {
            hl = std::abs(hl) >> 6;
            for (int i = 0; i < 3; i++) half[i] = (half[i] * 64) / hl;
        }
        int32_t hn[3] = {-half[0], -half[1], -half[2]};
        int32_t d = dot3(hn, e);
        int32_t shin = 0;
        if (d > 0) shin = 2 * (int32_t)(((int64_t)d * d) >> 12) - 4096;
        shin = std::max(0, std::min(4095, shin));
        if (useShin_) shin = shin_[shin >> 5] << 4;
        for (int c = 0; c < 3; c++) {
            col[c] += (spe_[c] * lightCol_[l][c] * shin) >> 17;
            col[c] += (dif_[c] * lightCol_[l][c] * diffuse12) >> 17;
            col[c] += (amb_[c] * lightCol_[l][c]) >> 5;
        }
    }
    cr_ = std::min(31, col[0]); cg_ = std::min(31, col[1]); cb_ = std::min(31, col[2]);
}

void Gpu3D::submitVertex() {
    if (!inBegin_) return;
    addVertex(transform(vx_, vy_, vz_));
}

void Gpu3D::addVertex(const Vtx& v) {
    switch (vtype_) {
    case 0:
        vbuf_.push_back(v);
        if (vbuf_.size() == 3) { emitPolygon(vbuf_.data(), 3); vbuf_.clear(); }
        break;
    case 1:
        vbuf_.push_back(v);
        if (vbuf_.size() == 4) { emitPolygon(vbuf_.data(), 4); vbuf_.clear(); }
        break;
    case 2: {   // triangle strip
        vbuf_.push_back(v);
        if (vbuf_.size() > 3) vbuf_.erase(vbuf_.begin());
        if (vbuf_.size() == 3) {
            Vtx tri[3] = {vbuf_[0], vbuf_[1], vbuf_[2]};
            if (stripCount_ & 1) std::swap(tri[0], tri[1]);
            stripCount_++;
            emitPolygon(tri, 3);
        }
        break;
    }
    default: {  // quad strip
        vbuf_.push_back(v);
        if (vbuf_.size() == 4) {
            Vtx q[4] = {vbuf_[0], vbuf_[1], vbuf_[3], vbuf_[2]};
            emitPolygon(q, 4);
            vbuf_.erase(vbuf_.begin(), vbuf_.begin() + 2);
        }
        break;
    }
    }
}


// ===================================================================== clipping and projection
namespace {
struct CV { int32_t x, y, z, w, r, g, b, s, t; };

inline int64_t planeDist(const CV& v, int plane) {
    switch (plane) {
        case 0: return (int64_t)v.x + v.w;
        case 1: return (int64_t)v.w - v.x;
        case 2: return (int64_t)v.y + v.w;
        case 3: return (int64_t)v.w - v.y;
        case 4: return (int64_t)v.z + v.w;
        default: return (int64_t)v.w - v.z;
    }
}

int clipPlane(const CV* in, int n, CV* out, int plane) {
    int m = 0;
    for (int i = 0; i < n; i++) {
        const CV& a = in[i]; const CV& b = in[(i + 1) % n];
        int64_t da = planeDist(a, plane), db = planeDist(b, plane);
        if (da >= 0) out[m++] = a;
        if ((da >= 0) != (db >= 0)) {
            int64_t den = da - db;
            auto L = [&](int32_t x, int32_t y) { return (int32_t)(x + (int64_t)(y - x) * da / den); };
            CV c;
            c.x = L(a.x, b.x); c.y = L(a.y, b.y); c.z = L(a.z, b.z); c.w = L(a.w, b.w);
            c.r = L(a.r, b.r); c.g = L(a.g, b.g); c.b = L(a.b, b.b); c.s = L(a.s, b.s); c.t = L(a.t, b.t);
            out[m++] = c;
        }
    }
    return m;
}
}  // namespace

void Gpu3D::emitPolygon(const Vtx* in, int n) {
    uint32_t attr = latchedAttr_;
    // Facing from the homogeneous determinant of the first three vertices (CCW in NDC = front). This stays correct for
    // polygons that cross the near plane: the determinant gives the true orientation as seen from the eye.
    double x0 = in[0].x, y0 = in[0].y, w0 = in[0].w, x1 = in[1].x, y1 = in[1].y, w1 = in[1].w, x2 = in[2].x, y2 = in[2].y, w2 = in[2].w;
    double det = x0 * (y1 * w2 - y2 * w1) - y0 * (x1 * w2 - x2 * w1) + w0 * (x1 * y2 - x2 * y1);
    if (det == 0) return;
    bool front = det > 0;
    if (front ? !(attr & 0x80) : !(attr & 0x40)) return;
    if (!(attr & 0x1000)) for (int i = 0; i < n; i++) if (in[i].z > in[i].w) return;   // crosses the far plane

    CV a[16], b[16];
    for (int i = 0; i < n; i++) std::memcpy(&a[i], &in[i], sizeof(CV));
    int cnt = n;
    for (int plane = 0; plane < 6; plane++) {
        cnt = clipPlane(a, cnt, b, plane);
        if (cnt < 3) return;
        std::memcpy(a, b, sizeof(CV) * cnt);
    }
    if (cnt > 10) cnt = 10;
    if (polys_.size() >= 2048) return;

    Poly p;
    p.n = cnt; p.attr = attr; p.tex = texParam_; p.pltt = pltt_;
    p.alpha = (attr >> 16) & 31; p.wire = p.alpha == 0; p.id = (attr >> 24) & 63;
    double vw = (uint8_t)(vpx1_ - vpx0_) + 1, vh = (uint8_t)(vpy1_ - vpy0_) + 1;
    int vpy = vpy0_ > 191 ? vpy0_ - 0xFF : vpy0_;   // desmume: Y1 above 191 wraps negative (Homie Rollerz)
    for (int i = 0; i < cnt; i++) {
        double w = a[i].w > 0 ? (double)a[i].w : 1.0;
        SVtx& s = p.v[i];
        s.sx = vpx0_ + ((double)a[i].x / w + 1.0) * 0.5 * vw;   // keep sub-pixel precision like desmume (16.16): rounding opens cracks at T-junctions
        s.sy = 192.0 - (vpy + ((double)a[i].y / w + 1.0) * 0.5 * vh);
        s.zn = std::min(1.0, std::max(0.0, ((double)a[i].z / w + 1.0) * 0.5));
        s.invW = 1.0 / w;
        s.r = a[i].r; s.g = a[i].g; s.b = a[i].b; s.s = a[i].s; s.t = a[i].t;
    }
    polys_.push_back(p);
}

bool Gpu3D::boxTest(const uint32_t* p) {
    int32_t x = (int16_t)(p[0] & 0xFFFF), y = (int16_t)(p[0] >> 16), z = (int16_t)(p[1] & 0xFFFF);
    int32_t w = (int16_t)(p[1] >> 16), h = (int16_t)(p[2] & 0xFFFF), d = (int16_t)(p[2] >> 16);
    int allOut[6] = {1, 1, 1, 1, 1, 1};
    for (int c = 0; c < 8; c++) {
        Vtx v = transform(x + ((c & 1) ? w : 0), y + ((c & 2) ? h : 0), z + ((c & 4) ? d : 0));
        CV cv = {v.x, v.y, v.z, v.w, 0, 0, 0, 0, 0};
        for (int pl = 0; pl < 6; pl++) if (planeDist(cv, pl) >= 0) allOut[pl] = 0;
    }
    for (int pl = 0; pl < 6; pl++) if (allOut[pl]) return false;
    return true;
}

// ===================================================================== texture memory
uint8_t Gpu3D::vr8(uint32_t addr) const {
    const uint8_t* p = m_.vram.texImageSlot((addr >> 17) & 3);
    if (!p) vramMiss_++;
    return p ? p[addr & 0x1FFFF] : 0;
}
uint16_t Gpu3D::vr16(uint32_t addr) const { return (uint16_t)(vr8(addr) | (vr8(addr + 1) << 8)); }
uint16_t Gpu3D::pal16(uint32_t addr) const {
    uint32_t slot = addr >> 14;
    if (slot >= 6) { palMiss_++; return 0; }
    const uint8_t* p = m_.vram.texPalSlot(slot);
    if (!p) { palMiss_++; return 0; }
    uint16_t v; std::memcpy(&v, p + (addr & 0x3FFE), 2);
    return v;
}

// Fetch one texel (integer coordinates before wrapping). Colors come back as 5-bit, alpha 0-31.
bool Gpu3D::texel(uint32_t tp, uint32_t pltt, int s, int t, int& r, int& g, int& b, int& a) {
    int fmt = (tp >> 26) & 7;
    int w = 8 << ((tp >> 20) & 7), h = 8 << ((tp >> 23) & 7);
    auto wrap = [](int c, int size, bool repeat, bool flip) {
        if (repeat) {
            if (flip) { int m = c & (size - 1); return (c & size) ? size - 1 - m : m; }
            return c & (size - 1);
        }
        return c < 0 ? 0 : c >= size ? size - 1 : c;
    };
    s = wrap(s, w, tp & 0x10000, tp & 0x40000);
    t = wrap(t, h, tp & 0x20000, tp & 0x80000);
    uint32_t base = (tp & 0xFFFF) * 8;
    uint32_t idx = (uint32_t)t * w + s;
    uint32_t palBase = pltt * 16;
    bool c0clear = tp & (1u << 29);
    uint16_t col = 0; a = 31;
    switch (fmt) {
    case 1: { uint8_t v = vr8(base + idx); int i = v & 31, al = v >> 5; col = pal16(palBase + i * 2); a = (al << 2) + (al >> 1); break; }
    case 2: { int i = (vr8(base + (idx >> 2)) >> ((idx & 3) * 2)) & 3; col = pal16(pltt * 8 + i * 2); if (i == 0 && c0clear) a = 0; break; }
    case 3: { int i = (vr8(base + (idx >> 1)) >> ((idx & 1) * 4)) & 15; col = pal16(palBase + i * 2); if (i == 0 && c0clear) a = 0; break; }
    case 4: { int i = vr8(base + idx); col = pal16(palBase + i * 2); if (i == 0 && c0clear) a = 0; break; }
    case 5: {   // 4x4 block compressed
        uint32_t blk = (uint32_t)(t >> 2) * (w >> 2) + (s >> 2);
        uint8_t row = vr8(base + (uint32_t)(t >> 2) * w + (uint32_t)(s >> 2) * 4 + (t & 3));
        int tc = (row >> ((s & 3) * 2)) & 3;
        uint32_t infoBase = base < 0x40000 ? 0x20000 : 0x60000;
        uint16_t info = vr16(infoBase + ((base & 0x1FFFF) >> 1) + blk * 2);
        uint32_t pa = palBase + (info & 0x3FFF) * 4;
        int mode = info >> 14;
        uint16_t c0 = pal16(pa), c1 = pal16(pa + 2);
        auto mix = [](uint16_t x, uint16_t y, int wx, int wy) {
            int rr = ((x & 31) * wx + (y & 31) * wy) >> 3, gg = (((x >> 5) & 31) * wx + ((y >> 5) & 31) * wy) >> 3, bb = (((x >> 10) & 31) * wx + ((y >> 10) & 31) * wy) >> 3;
            return (uint16_t)(rr | (gg << 5) | (bb << 10));
        };
        switch (tc) {
            case 0: col = c0; break;
            case 1: col = c1; break;
            case 2: col = mode == 1 ? mix(c0, c1, 4, 4) : mode == 3 ? mix(c0, c1, 5, 3) : pal16(pa + 4); break;
            default: if (mode & 1) { if (mode == 3) col = mix(c0, c1, 3, 5); else a = 0; } else if (mode == 2) col = pal16(pa + 6); else a = 0; break;
        }
        break;
    }
    case 6: { uint8_t v = vr8(base + idx); int i = v & 7, al = v >> 3; col = pal16(palBase + i * 2); a = al; break; }
    case 7: { uint16_t v = vr16(base + idx * 2); col = v; a = (v & 0x8000) ? 31 : 0; break; }
    default: return false;
    }
    r = col & 31; g = (col >> 5) & 31; b = (col >> 10) & 31;
    return a > 0;
}

// ===================================================================== shading
bool Gpu3D::shade(const Poly& p, double, double r, double g, double b, double s, double t,
                  int& oR, int& oG, int& oB, int& oA) {
    auto c5 = [](double v) { return (int)std::max(0.0, std::min(31.0, std::floor(v + 0.5))); };
    int vr = expand6(c5(r)), vg = expand6(c5(g)), vb = expand6(c5(b));
    int mode = (p.attr >> 4) & 3;
    int pa = p.wire ? 31 : p.alpha;   // desmume always uses the polygon alpha; DISP3DCNT bit 3 only enables blending into the buffer
    bool useTex = (d3_ & 1) && ((p.tex >> 26) & 7) != 0;
    int tr = 0, tg = 0, tb = 0, ta = 31;
    if (useTex) {
        if (!texel(p.tex, p.pltt, (int)std::floor(s / 16.0), (int)std::floor(t / 16.0), tr, tg, tb, ta)) ta = 0;
        tr = expand6(tr); tg = expand6(tg); tb = expand6(tb);
    }
    auto mod = [](int a, int b2) { return ((a + 1) * (b2 + 1) - 1) >> 6; };
    switch (mode) {
    case 2: {   // toon / highlight: the vertex red channel indexes the toon table
        int idx = c5(r);
        uint16_t tc; std::memcpy(&tc, &m_.io9[0x380 + idx * 2], 2);
        int cr = expand6(tc & 31), cg = expand6((tc >> 5) & 31), cb = expand6((tc >> 10) & 31);
        if (d3_ & 2) {   // highlight
            int bR = useTex ? mod(tr, vr) : vr, bG = useTex ? mod(tg, vr) : vr, bB = useTex ? mod(tb, vr) : vr;
            oR = std::min(63, bR + cr); oG = std::min(63, bG + cg); oB = std::min(63, bB + cb);
        } else {
            oR = useTex ? mod(tr, cr) : cr; oG = useTex ? mod(tg, cg) : cg; oB = useTex ? mod(tb, cb) : cb;
        }
        oA = useTex ? (((ta + 1) * (pa + 1) - 1) >> 5) : pa;
        break;
    }
    case 1:   // decal
        if (useTex) { oR = (tr * ta + vr * (31 - ta)) >> 5; oG = (tg * ta + vg * (31 - ta)) >> 5; oB = (tb * ta + vb * (31 - ta)) >> 5; }
        else { oR = vr; oG = vg; oB = vb; }
        oA = pa;
        break;
    case 3:   // shadow: only the polygon's own colour and alpha (desmume: outColor = vtxColor); masks never reach here
        oR = vr; oG = vg; oB = vb; oA = pa;
        break;
    default:   // modulation
        if (useTex) { oR = mod(tr, vr); oG = mod(tg, vg); oB = mod(tb, vb); oA = ((ta + 1) * (pa + 1) - 1) >> 5; }
        else { oR = vr; oG = vg; oB = vb; oA = pa; }
        break;
    }
    if (oA <= 0) return false;
    if ((d3_ & 4) && oA <= (int)(rd32(0x340) & 31)) return false;   // alpha test
    return true;
}

// ===================================================================== rasterizer
void Gpu3D::plotPixel(const Poly& p, int x, int y, int depth, int R, int G, int B, int A) {
    Pixel& d = px_[y * 256 + x];
    bool pass = (p.attr & 0x4000) ? std::abs(depth - d.depth) <= 0x200 : depth < d.depth;
    if (!pass) return;
    if (A >= 31) {
        d.depth = depth; d.r = (uint8_t)R; d.g = (uint8_t)G; d.b = (uint8_t)B; d.a = 31;
        d.id = (uint8_t)p.id; d.opaque = 1; d.trans = 0; d.fog = (p.attr >> 15) & 1;
        return;
    }
    if (d.tid == p.id) return;   // translucent pixels never blend over the same polygon ID
    // desmume alphaBlend(): with blending disabled (DISP3DCNT bit 3 clear) the translucent pixel replaces the destination and
    // keeps its alpha, which the 2D compositor then blends against the layers behind the 3D layer (Mario Kart DS shadows).
    if (d.a == 0 || !(d3_ & 8)) { d.r = (uint8_t)R; d.g = (uint8_t)G; d.b = (uint8_t)B; d.a = (uint8_t)A; }
    else {
        d.r = (uint8_t)((R * (A + 1) + d.r * (31 - A)) >> 5);
        d.g = (uint8_t)((G * (A + 1) + d.g * (31 - A)) >> 5);
        d.b = (uint8_t)((B * (A + 1) + d.b * (31 - A)) >> 5);
        d.a = (uint8_t)std::max<int>(d.a, A);
    }
    if (p.attr & 0x800) d.depth = depth;
    d.tid = (uint8_t)p.id;
    d.opaque = 0; d.trans = 1;
    d.fog = (p.attr >> 15) & 1;
}

namespace {
struct Attr { double z, iw, r, g, b, s, t; };
inline Attr lerpAttr(const Attr& a, const Attr& b, double t) {
    return {a.z + (b.z - a.z) * t, a.iw + (b.iw - a.iw) * t, a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t,
            a.b + (b.b - a.b) * t, a.s + (b.s - a.s) * t, a.t + (b.t - a.t) * t};
}
}

void Gpu3D::drawPoly(const Poly& p, bool depthW) {
    const bool shadow = ((p.attr >> 4) & 3) == 3 && !p.wire;
    Attr av[10];
    double fymin = 1e9, fymax = -1e9;
    for (int i = 0; i < p.n; i++) {
        const SVtx& v = p.v[i];
        av[i] = {v.zn, v.invW, v.r * v.invW, v.g * v.invW, v.b * v.invW, v.s * v.invW, v.t * v.invW};
        fymin = std::min(fymin, v.sy); fymax = std::max(fymax, v.sy);
    }
    int ymin = std::max((int)std::floor(fymin), 0), ymax = std::min((int)std::ceil(fymax), 191);
    for (int y = ymin; y <= ymax; y++) {
        double yc = y + 0.5, xl = 1e30, xr = -1e30;
        Attr L{}, R{};
        for (int i = 0; i < p.n; i++) {
            int j = (i + 1) % p.n;
            const SVtx *a = &p.v[i], *b = &p.v[j];
            const Attr *aa = &av[i], *ab = &av[j];
            if (a->sy == b->sy) continue;
            if (a->sy > b->sy) { std::swap(a, b); std::swap(aa, ab); }
            if (!(yc >= a->sy && yc < b->sy)) continue;
            double t = (yc - a->sy) / (b->sy - a->sy);
            double x = a->sx + t * (b->sx - a->sx);
            Attr at = lerpAttr(*aa, *ab, t);
            if (x < xl) { xl = x; L = at; }
            if (x > xr) { xr = x; R = at; }
        }
        if (xr <= xl) continue;
        int x0 = std::max(0, (int)std::ceil(xl - 0.5)), x1 = std::min(256, (int)std::ceil(xr - 0.5));
        for (int x = x0; x < x1; x++) {
            double u = ((x + 0.5) - xl) / (xr - xl);
            Attr a = lerpAttr(L, R, u);
            if (a.iw <= 0) continue;
            const double w = 1.0 / a.iw;   // the one divide per pixel; everything perspective-correct is attr * w
            int depth = depthW ? (int)std::min(16777215.0, w) : (int)(std::min(1.0, std::max(0.0, a.z)) * 16777215.0);
            Pixel& d = px_[y * 256 + x];
            bool pass = (p.attr & 0x4000) ? std::abs(depth - d.depth) <= 0x200 : depth < d.depth;
            if (shadow) {
                // Shadow polygons (desmume _pixel): a mask (ID 0) never draws; where it FAILS the depth test it sets the
                // stencil bit. A shadow polygon (ID != 0) draws only where the stencil is set and the opaque polygon
                // underneath has a different ID, then clears the stencil.
                if (p.id == 0) { if (!pass) d.stencil = 1; continue; }
                if (!pass || !d.stencil || d.id == p.id) continue;
                d.stencil = 0;
            } else if (!pass) continue;
            int R6, G6, B6, A5;
            if (!shade(p, a.iw, a.r * w, a.g * w, a.b * w, a.s * w, a.t * w, R6, G6, B6, A5)) continue;
            plotPixel(p, x, y, depth, R6, G6, B6, A5);
        }
    }
}

void Gpu3D::drawWire(const Poly& p, bool depthW) {
    for (int i = 0; i < p.n; i++) {
        const SVtx& a = p.v[i]; const SVtx& b = p.v[(i + 1) % p.n];
        double dx = std::fabs(b.sx - a.sx), dy = std::fabs(b.sy - a.sy); int steps = (int)std::ceil(std::max(dx, dy));
        for (int k = 0; k <= steps; k++) {
            double t = steps ? (double)k / steps : 0;
            int x = (int)std::lround(a.sx + (b.sx - a.sx) * t), y = (int)std::lround(a.sy + (b.sy - a.sy) * t);
            if (x < 0 || x > 255 || y < 0 || y > 191) continue;
            double iw = a.invW + (b.invW - a.invW) * t;
            double z = a.zn + (b.zn - a.zn) * t;
            int depth = depthW ? (int)std::min(16777215.0, 1.0 / iw) : (int)(z * 16777215.0);
            Poly q = p; q.wire = true;
            int R6, G6, B6, A5;
            double r = a.r + (b.r - a.r) * t, g = a.g + (b.g - a.g) * t, bl = a.b + (b.b - a.b) * t;
            double s = a.s + (b.s - a.s) * t, tt = a.t + (b.t - a.t) * t;
            if (!shade(q, iw, r, g, bl, s, tt, R6, G6, B6, A5)) continue;
            plotPixel(q, x, y, depth, R6, G6, B6, 31);
        }
    }
}

// ===================================================================== frame
void Gpu3D::vblank() {
    if (!swapPending_) return;
    swapPending_ = false;
    render();
}

void Gpu3D::render() {
#if DSEMU_DIAG
    auto t0 = std::chrono::steady_clock::now();
    renderImpl();
    renderMsTotal_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
#else
    renderImpl();
#endif
}

void Gpu3D::renderImpl() {
    d3_ = rd32(0x60);
    renders_++; lastPolys_ = (uint32_t)pendingPolys_.size();
    uint16_t pow; std::memcpy(&pow, &m_.io9[0x304], 2);
    if (!(pow & 1) || !(pow & 4)) { std::fill(out_.begin(), out_.end(), 0u); return; }

    uint32_t cc = rd32(0x350), cd = rd32(0x354);
    Pixel clr;
    clr.r = (uint8_t)expand6(cc & 31); clr.g = (uint8_t)expand6((cc >> 5) & 31); clr.b = (uint8_t)expand6((cc >> 10) & 31);
    clr.a = (uint8_t)((cc >> 16) & 31); clr.id = (uint8_t)((cc >> 24) & 63); clr.tid = 0xFF; clr.fog = (cc >> 15) & 1; clr.opaque = 0; clr.trans = 0; clr.stencil = 0;
    clr.depth = (int32_t)(((cd & 0x7FFF) * 0x200) + 0x1FF);
    std::fill(px_.begin(), px_.end(), clr);

#if DSEMU_DIAG
    std::memset(statIdOpaque_, 0, sizeof statIdOpaque_); std::memset(statIdShadow_, 0, sizeof statIdShadow_); std::memset(statShadowAlpha_, 0, sizeof statShadowAlpha_);
    std::memset(statFmt_, 0, sizeof statFmt_); std::memset(statMode_, 0, sizeof statMode_); statTrans_ = statLit_ = 0;
    for (const Poly& p : pendingPolys_) {
        statFmt_[(p.tex >> 26) & 7]++; statMode_[(p.attr >> 4) & 3]++;
        if (p.alpha < 31) statTrans_++;
        if (p.attr & 0xF) statLit_++;
        if (((p.attr >> 4) & 3) == 3) { statIdShadow_[(p.attr >> 24) & 63]++; statShadowAlpha_[p.alpha & 31]++; } else if (p.alpha >= 31) statIdOpaque_[(p.attr >> 24) & 63]++;
    }
#endif
    std::vector<const Poly*> opaque, trans;
    for (const Poly& p : pendingPolys_) {
        if (!p.wire && p.alpha < 31) trans.push_back(&p); else opaque.push_back(&p);
    }
    if (!manualSort_) {
        auto yMin = [](const Poly* p) { int y = 9999; for (int i = 0; i < p->n; i++) y = std::min(y, (int)std::lround(p->v[i].sy)); return y; };
        std::stable_sort(trans.begin(), trans.end(), [&](const Poly* a, const Poly* b) { return yMin(a) < yMin(b); });
    }
    for (const Poly* p : opaque) { if (p->wire) drawWire(*p, wBuffer_); else drawPoly(*p, wBuffer_); }
    for (const Poly* p : trans) drawPoly(*p, wBuffer_);

    // Edge marking, following desmume SoftRasterizerRenderer::RenderEdgeMarkingAndFog. A pixel is an edge when a
    // neighbour has a different polygon ID and lies in front of (or at) this pixel, so the FARTHER pixel is marked, using
    // the edge colour of the nearer polygon's ID. Translucent pixels are never marked. Beyond the screen border the clear
    // plane counts as the neighbour. With anti-aliasing enabled the edge is blended at alpha 16 instead of being opaque.
    if (d3_ & 0x20) {
        const uint8_t eA = (d3_ & 0x10) ? 16 : 31;
        const int clearId = clr.id, clearDepth = clr.depth;
        auto edgeColor = [&](int id, uint8_t& r, uint8_t& g, uint8_t& b) {
            uint16_t ec; std::memcpy(&ec, &m_.io9[0x330 + (id >> 3) * 2], 2);
            r = (uint8_t)expand6(ec & 31); g = (uint8_t)expand6((ec >> 5) & 31); b = (uint8_t)expand6((ec >> 10) & 31);
        };
        for (int y = 0; y < 192; y++) for (int x = 0; x < 256; x++) {
            Pixel& d = px_[y * 256 + x];
            if (d.trans) continue;
            const int id = d.id, depth = d.depth;
            const bool clearEdge = (id != clearId) && (depth < clearDepth);
            auto test = [&](int nx, int ny, int& nid) {
                if (nx < 0 || nx > 255 || ny < 0 || ny > 191) { nid = -1; return clearEdge; }
                const Pixel& n = px_[ny * 256 + nx]; nid = n.id;
                return id != n.id && depth >= n.depth;
            };
            int rid, did, lid, uid;
            bool right = test(x + 1, y, rid), down = test(x, y + 1, did), left = test(x - 1, y, lid), up = test(x, y - 1, uid);
            if (!(right || down || left || up)) continue;
            int cid = id;
            if (right) { if (rid >= 0) cid = rid; }
            else if (down) { if (did >= 0) cid = did; }
            else if (left) { if (lid >= 0) cid = lid; }
            else if (up) { if (uid >= 0) cid = uid; }
            uint8_t er, eg, eb; edgeColor(cid, er, eg, eb);
            if (eA == 31 || d.a == 0) { d.r = er; d.g = eg; d.b = eb; d.a = eA; }
            else {
                int al = eA + 1, inv = 32 - al;
                d.r = (uint8_t)((al * er + inv * d.r) >> 5); d.g = (uint8_t)((al * eg + inv * d.g) >> 5); d.b = (uint8_t)((al * eb + inv * d.b) >> 5);
                d.a = (uint8_t)std::max<int>(eA, d.a);
            }
        }
    }
    // Fog
    if (d3_ & 0x80) {
        uint32_t fc = rd32(0x358), off = rd32(0x35C) & 0x7FFF;
        int shift = (d3_ >> 8) & 0xF, step = std::max(1, 0x400 >> shift);
        bool alphaOnly = d3_ & 0x40;
        for (auto& d : px_) {
            if (!d.fog) continue;
            int z15 = d.depth >> 9, dens;
            if (z15 < (int)off) dens = m_.io9[0x360];
            else { int i = (z15 - (int)off) / step; dens = m_.io9[0x360 + std::min(i, 31)]; }
            dens &= 0x7F; if (dens >= 127) dens = 128;
            int fa = (fc >> 16) & 31;
            if (!alphaOnly) {
                d.r = (uint8_t)((d.r * (128 - dens) + expand6(fc & 31) * dens) >> 7);
                d.g = (uint8_t)((d.g * (128 - dens) + expand6((fc >> 5) & 31) * dens) >> 7);
                d.b = (uint8_t)((d.b * (128 - dens) + expand6((fc >> 10) & 31) * dens) >> 7);
            }
            d.a = (uint8_t)((d.a * (128 - dens) + fa * dens) >> 7);
        }
    }
    for (int i = 0; i < 256 * 192; i++) {
        const Pixel& d = px_[i];
        out_[i] = d.a ? (0x80000000u | ((uint32_t)d.a << 16) | (uint32_t)((d.r >> 1) | ((d.g >> 1) << 5) | ((d.b >> 1) << 10))) : 0;
    }
}

std::string Gpu3D::report() const {
    char b[200];
    std::string out;
    std::snprintf(b, sizeof b, "3D engine: swaps=%u renders=%u polygons in last render=%u vertices submitted=%u (DISP3DCNT=%08X)\n",
                  swaps_, renders_, lastPolys_, vertsSubmitted_, rd32(0x60));
    out += b;
    std::snprintf(b, sizeof b, "3D render time: %.2f ms per frame on average over %u frames\n", renders_ ? renderMsTotal_ / renders_ : 0.0, renders_);
    out += b;
    std::snprintf(b, sizeof b, "3D last frame: polygons by texture format 0-7:");
    out += b;
    for (int i = 0; i < 8; i++) { std::snprintf(b, sizeof b, " %u", statFmt_[i]); out += b; }
    std::snprintf(b, sizeof b, "; by mode (modulate/decal/toon-highlight/shadow): %u %u %u %u; translucent=%u lit=%u\n", statMode_[0], statMode_[1], statMode_[2], statMode_[3], statTrans_, statLit_);
    out += b;
    {
        std::string t = "3D polygon IDs, last frame - opaque (id:count):";
        for (int i = 0; i < 64; i++) if (statIdOpaque_[i]) { std::snprintf(b, sizeof b, " %d:%u", i, statIdOpaque_[i]); t += b; }
        t += "   shadow (id:count):";
        for (int i = 0; i < 64; i++) if (statIdShadow_[i]) { std::snprintf(b, sizeof b, " %d:%u", i, statIdShadow_[i]); t += b; }
        t += "   shadow alpha (a:count):";
        for (int i = 0; i < 32; i++) if (statShadowAlpha_[i]) { std::snprintf(b, sizeof b, " %d:%u", i, statShadowAlpha_[i]); t += b; }
        out += t + "\n";
    }
    std::snprintf(b, sizeof b, "3D texture fetches from unmapped VRAM: %u, from unmapped texture palette: %u (total since start)\n", vramMiss_, palMiss_);
    out += b;
    out += "3D commands seen (opcode:count):";
    int shown = 0;
    for (int i = 0; i < 0x80; i++) if (cmdCount_[i]) { std::snprintf(b, sizeof b, " %02X:%u", i, cmdCount_[i]); out += b; shown++; }
    if (!shown) out += " none";
    out += "\n";
    return out;
}

} // namespace dsemu
