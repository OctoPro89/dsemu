#include "vram.h"

namespace dsemu {

namespace {
const int kBankBytes[Vram::kBanks] = {128 << 10, 128 << 10, 128 << 10, 128 << 10, 64 << 10, 16 << 10, 16 << 10, 32 << 10, 16 << 10};
const int kLcdcPage[Vram::kBanks] = {0, 8, 16, 24, 32, 36, 37, 38, 40};
}

Vram::Vram() {
    for (int i = 0; i < kBanks; i++) data_[i].assign(kBankBytes[i], 0);
    rebuild();
}

void Vram::setCnt(int bank, uint8_t v) {
    if (bank < 0 || bank >= kBanks) return;
    cnt_[bank] = v;
    rebuild();
}

uint8_t Vram::arm7Status() const {
    uint8_t s = 0;
    if ((cnt_[2] & 0x87) == 0x82) s |= 1;
    if ((cnt_[3] & 0x87) == 0x82) s |= 2;
    return s;
}

void Vram::rebuild() {
    auto clear = [](Slot* t, int n) { for (int i = 0; i < n; i++) t[i].n = 0; };
    clear(bgA_, 32); clear(bgB_, 8); clear(objA_, 16); clear(objB_, 8); clear(arm7_, 16); clear(lcdc_, 41);
    for (auto& e : bgExt_) for (auto& p : e) p = nullptr;
    objExt_[0] = objExt_[1] = nullptr;
    for (auto& p : texImg_) p = nullptr;
    for (auto& p : texPal_) p = nullptr;

    for (int b = 0; b < kBanks; b++) {
        uint8_t c = cnt_[b];
        if (!(c & 0x80)) continue;
        int mst = c & 7, ofs = (c >> 3) & 3;
        uint8_t* base = data_[b].data();
        int np = kBankBytes[b] >> 14;
        auto add = [&](Slot* t, int tn, int first) {
            for (int i = 0; i < np; i++) {
                int pg = first + i;
                if (pg < 0 || pg >= tn) continue;
                Slot& s = t[pg];
                if (s.n < 4) s.p[s.n++] = base + i * 0x4000;
            }
        };
        int fgPage = (ofs & 1) + (ofs >> 1) * 4;   // F/G placement in 16 KB pages
        switch (b) {
        case 0: case 1:   // A, B
            if (mst == 0) add(lcdc_, 41, kLcdcPage[b]);
            else if (mst == 1) add(bgA_, 32, ofs * 8);
            else if (mst == 2) add(objA_, 16, (ofs & 1) * 8);
            else if (mst == 3) texImg_[ofs] = base;
            break;
        case 2:           // C
            if (mst == 0) add(lcdc_, 41, kLcdcPage[b]);
            else if (mst == 1) add(bgA_, 32, ofs * 8);
            else if (mst == 2) add(arm7_, 16, (ofs & 1) * 8);
            else if (mst == 3) texImg_[ofs] = base;
            else if (mst == 4) add(bgB_, 8, 0);
            break;
        case 3:           // D
            if (mst == 0) add(lcdc_, 41, kLcdcPage[b]);
            else if (mst == 1) add(bgA_, 32, ofs * 8);
            else if (mst == 2) add(arm7_, 16, (ofs & 1) * 8);
            else if (mst == 3) texImg_[ofs] = base;
            else if (mst == 4) add(objB_, 8, 0);
            break;
        case 4:           // E (64 KB)
            if (mst == 0) add(lcdc_, 41, kLcdcPage[b]);
            else if (mst == 1) add(bgA_, 32, 0);
            else if (mst == 2) add(objA_, 16, 0);
            else if (mst == 3) for (int i = 0; i < 4; i++) texPal_[i] = base + i * 0x4000;
            else if (mst == 4) for (int i = 0; i < 4; i++) bgExt_[0][i] = base + i * 0x2000;
            break;
        case 5: case 6:   // F, G (16 KB)
            if (mst == 0) add(lcdc_, 41, kLcdcPage[b]);
            else if (mst == 1) add(bgA_, 32, fgPage);
            else if (mst == 2) add(objA_, 16, fgPage);
            else if (mst == 3) { if (fgPage < 6) texPal_[fgPage] = base; }
            else if (mst == 4) { bgExt_[0][(ofs & 1) * 2] = base; bgExt_[0][(ofs & 1) * 2 + 1] = base + 0x2000; }
            else if (mst == 5) objExt_[0] = base;
            break;
        case 7:           // H (32 KB)
            if (mst == 0) add(lcdc_, 41, kLcdcPage[b]);
            else if (mst == 1) {
                add(bgB_, 8, 0);
                add(bgB_, 8, 4);   // desmume "unexpected mirroring" (tested with NSMB's world map): H also appears at 0x10000
            }
            else if (mst == 2) for (int i = 0; i < 4; i++) bgExt_[1][i] = base + i * 0x2000;
            break;
        case 8:           // I (16 KB)
            if (mst == 0) add(lcdc_, 41, kLcdcPage[b]);
            else if (mst == 1) {
                add(bgB_, 8, 2);
                add(bgB_, 8, 3);   // mirrors seen on hardware (desmume): I repeats at pages 3, 6 and 7
                add(bgB_, 8, 6);
                add(bgB_, 8, 7);
            }
            else if (mst == 2) {
                add(objB_, 8, 0);
                add(objB_, 8, 1);  // a sprite can run off the end of the 16 KB and wrap (FF3 ending lens flare)
            }
            else if (mst == 3) objExt_[1] = base;
            break;
        }
    }
}

uint32_t Vram::read9(uint32_t a, int size) const {
    switch ((a >> 21) & 7) {
        case 0: return engineRead(BgA, a, size);
        case 1: return engineRead(BgB, a, size);
        case 2: return engineRead(ObjA, a, size);
        case 3: return engineRead(ObjB, a, size);
        default: {
            uint32_t off = (a & 0x00FFFFFF) - 0x800000;
            if (off >= 0xA4000) return 0;
            off &= ~(uint32_t)(size - 1);
            return readSlot(lcdc_[off >> 14], off & 0x3FFF, size);
        }
    }
}

void Vram::write9(uint32_t a, uint32_t v, int size) {
    Slot* t; uint32_t off;
    switch ((a >> 21) & 7) {
        case 0: t = bgA_; off = a & 0x7FFFF; break;
        case 1: t = bgB_; off = a & 0x1FFFF; break;
        case 2: t = objA_; off = a & 0x3FFFF; break;
        case 3: t = objB_; off = a & 0x1FFFF; break;
        default:
            off = (a & 0x00FFFFFF) - 0x800000;
            if (off >= 0xA4000) return;
            t = lcdc_;
            break;
    }
    off &= ~(uint32_t)(size - 1);
    writeSlot(t[off >> 14], off & 0x3FFF, v, size);
}

uint32_t Vram::read7(uint32_t a, int size) const {
    uint32_t off = a & 0x3FFFF & ~(uint32_t)(size - 1);
    return readSlot(arm7_[off >> 14], off & 0x3FFF, size);
}

void Vram::write7(uint32_t a, uint32_t v, int size) {
    uint32_t off = a & 0x3FFFF & ~(uint32_t)(size - 1);
    writeSlot(arm7_[off >> 14], off & 0x3FFF, v, size);
}

} // namespace dsemu
