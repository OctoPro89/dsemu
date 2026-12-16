#pragma once
// The DS has nine VRAM banks (A-I, 656 KB total) that VRAMCNT_x registers map to different jobs:
// LCDC (raw), BG/OBJ memory for engine A/B, ARM7 work RAM, extended palettes, 3D texture slots.
// Mapping is kept as 16 KB page tables so CPU accesses and the 2D renderers share one view.
#include <cstdint>
#include <cstring>
#include <vector>

namespace dsemu {

class Vram {
public:
    enum Region { BgA, BgB, ObjA, ObjB };
    static constexpr int kBanks = 9;   // A..I

    Vram();

    void setCnt(int bank, uint8_t v);
    uint8_t cnt(int bank) const { return cnt_[bank]; }
    uint8_t arm7Status() const;        // VRAMSTAT: bit0 = bank C mapped to ARM7, bit1 = bank D

    // CPU views (addr is a full 0x06xxxxxx address, size 1/2/4, already aligned)
    uint32_t read9(uint32_t addr, int size) const;
    void write9(uint32_t addr, uint32_t v, int size);
    uint32_t read7(uint32_t addr, int size) const;
    void write7(uint32_t addr, uint32_t v, int size);

    // Renderer view: offset from the start of the engine's BG or OBJ region
    uint32_t engineRead(Region r, uint32_t off, int size) const {
        const Slot* t; uint32_t mask;
        switch (r) {
            case BgA: t = bgA_; mask = 0x7FFFF; break;
            case BgB: t = bgB_; mask = 0x1FFFF; break;
            case ObjA: t = objA_; mask = 0x3FFFF; break;
            default: t = objB_; mask = 0x1FFFF; break;
        }
        off &= mask & ~(uint32_t)(size - 1);
        return readSlot(t[off >> 14], off & 0x3FFF, size);
    }

    // Diagnostics: is this offset of the engine's BG/OBJ region backed by any bank? (bit i of pageMask = 16 KB page i)
    bool mapped(Region r, uint32_t off) const { return pageMask(r) >> ((off & (r == BgA ? 0x7FFFF : r == ObjA ? 0x3FFFF : 0x1FFFF)) >> 14) & 1; }
    uint32_t pageMask(Region r) const {
        const Slot* t; int n;
        switch (r) { case BgA: t = bgA_; n = 32; break; case BgB: t = bgB_; n = 8; break; case ObjA: t = objA_; n = 16; break; default: t = objB_; n = 8; break; }
        uint32_t m = 0; for (int i = 0; i < n; i++) if (t[i].n) m |= 1u << i;
        return m;
    }

    // Extended palettes (8 KB slots) as mapped for each engine; nullptr when not mapped.
    const uint8_t* bgExtPal(int eng, int slot) const { return bgExt_[eng][slot]; }
    const uint8_t* objExtPal(int eng) const { return objExt_[eng]; }

    // Raw bank access (VRAM display mode, DMA tests, ...)
    const uint8_t* bankData(int b) const { return data_[b].data(); }
    uint8_t* bankMut(int b) { return data_[b].data(); }   // display capture writes straight into a bank

    // 3D texture mapping (used from M6)
    const uint8_t* texImageSlot(int slot) const { return texImg_[slot]; }   // 4 slots x 128 KB
    const uint8_t* texPalSlot(int slot) const { return texPal_[slot]; }     // 6 slots x 16 KB

private:
    struct Slot { uint8_t* p[4]; uint8_t n; };
    static uint32_t readSlot(const Slot& s, uint32_t inPage, int size) {
        uint32_t v = 0;
        for (int i = 0; i < s.n; i++) { uint32_t t = 0; std::memcpy(&t, s.p[i] + inPage, size); v |= t; }
        return v;
    }
    static void writeSlot(Slot& s, uint32_t inPage, uint32_t v, int size) {
        for (int i = 0; i < s.n; i++) std::memcpy(s.p[i] + inPage, &v, size);
    }
    void rebuild();

    std::vector<uint8_t> data_[kBanks];
    uint8_t cnt_[kBanks] = {};
    Slot bgA_[32], bgB_[8], objA_[16], objB_[8], arm7_[16], lcdc_[41];
    const uint8_t* bgExt_[2][4] = {};
    const uint8_t* objExt_[2] = {};
    const uint8_t* texImg_[4] = {};
    const uint8_t* texPal_[6] = {};
};

} // namespace dsemu
