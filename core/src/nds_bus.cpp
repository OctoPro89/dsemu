#include "nds_bus.h"
#include <cstring>

namespace dsemu {

namespace {
template <class T> inline T load(const uint8_t* base, uint32_t off) { T v; std::memcpy(&v, base + off, sizeof(T)); return v; }
template <class T> inline void store(uint8_t* base, uint32_t off, T v) { std::memcpy(base + off, &v, sizeof(T)); }
}

// ------------------------------------------------------------------ ARM9
uint8_t* Arm9Bus::region(uint32_t a, uint32_t& mask) {
    // DTCM has priority over ITCM for data accesses.
    if (a - dtcmLo_ < dtcmSize_) { mask = 0x3FFF; return m_.dtcm.data(); }
    if (a < itcmEnd_) { mask = 0x7FFF; return m_.itcm.data(); }
    switch (a >> 24) {
        case 0x02: mask = 0x3FFFFF; return m_.mainRam.data();
        case 0x03:
            switch (m_.wramcnt & 3) {
                case 0: mask = 0x7FFF; return m_.sharedWram.data();
                case 1: mask = 0x3FFF; return m_.sharedWram.data() + 0x4000;
                case 2: mask = 0x3FFF; return m_.sharedWram.data();
                default: return nullptr;
            }
        case 0x05: mask = 0x7FF; return m_.palette.data();
        case 0x07: mask = 0x7FF; return m_.oam.data();
        case 0xFF: if (a >= 0xFFFF0000u) { mask = 0xFFF; return m_.bios9.data(); } return nullptr;
        default: return nullptr;
    }
}

template <class T> T Arm9Bus::rd(uint32_t a) {
    if ((a >> 24) == 0x04 && !(a - dtcmLo_ < dtcmSize_))
        return io_ ? (T)io_->ioRead(9, a & ~(uint32_t)(sizeof(T) - 1), sizeof(T)) : (T)0;
    if ((a >> 24) == 0x06 && !(a - dtcmLo_ < dtcmSize_) && !(a < itcmEnd_)) return (T)m_.vram.read9(a, sizeof(T));
    uint32_t mask; uint8_t* p = region(a, mask);
    if (!p) { if (io_) io_->unmapped(9, a, false); return 0; }
    return load<T>(p, a & mask & ~(uint32_t)(sizeof(T) - 1));
}

template <class T> void Arm9Bus::wr(uint32_t a, uint32_t v) {
    if ((a >> 24) == 0x04 && !(a - dtcmLo_ < dtcmSize_)) {
        if (io_) io_->ioWrite(9, a & ~(uint32_t)(sizeof(T) - 1), v, sizeof(T));
        return;
    }
    if ((a >> 24) == 0x06 && !(a - dtcmLo_ < dtcmSize_) && !(a < itcmEnd_)) { m_.vram.write9(a, v, sizeof(T)); return; }
    uint32_t mask; uint8_t* p = region(a, mask);
    if (!p) { if (io_) io_->unmapped(9, a, true); return; }
    uint32_t off = a & mask & ~(uint32_t)(sizeof(T) - 1);
    if (p == m_.bios9.data()) return;  // ROM
    if (sizeof(T) == 1 && (p == m_.palette.data() || p == m_.oam.data())) return;  // 8-bit writes ignored
    store<T>(p, off, (T)v);
}

uint32_t Arm9Bus::read8(uint32_t a) { uint32_t v = rd<uint8_t>(a); if (trace_) io_->traceMem(9, a, v, 1, false); return v; }
uint32_t Arm9Bus::read16(uint32_t a) { uint32_t v = rd<uint16_t>(a); if (trace_) io_->traceMem(9, a, v, 2, false); return v; }
uint32_t Arm9Bus::read32(uint32_t a) { uint32_t v = rd<uint32_t>(a); if (trace_) io_->traceMem(9, a, v, 4, false); return v; }
void Arm9Bus::write8(uint32_t a, uint32_t v) { if (trace_) io_->traceMem(9, a, v & 0xFF, 1, true); wr<uint8_t>(a, v); }
void Arm9Bus::write16(uint32_t a, uint32_t v) { if (trace_) io_->traceMem(9, a, v & 0xFFFF, 2, true); wr<uint16_t>(a, v); }
void Arm9Bus::write32(uint32_t a, uint32_t v) { if (trace_) io_->traceMem(9, a, v, 4, true); wr<uint32_t>(a, v); }

void Arm9Bus::updateTcm() {
    auto sat = [](uint64_t v) { return v > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)v; };
    dtcmLo_ = dtcmReg_ & 0xFFFFF000u;
    dtcmSize_ = (control_ & (1u << 16)) ? sat(512ull << ((dtcmReg_ >> 1) & 31)) : 0;
    itcmEnd_ = (control_ & (1u << 18)) ? sat(512ull << ((itcmReg_ >> 1) & 31)) : 0;
}

uint32_t Arm9Bus::cp15Read(uint32_t crn, uint32_t crm, uint32_t op2) {
    if (crn == 0 && crm == 0) return op2 == 1 ? 0x0F0D2112u : 0x41059461u;  // cache type / main ID
    if (crn == 0 && crm == 0 && op2 == 2) return 0x00140180;   // TCM sizes: ITCM 32 KB, DTCM 16 KB
    if (crn == 1 && crm == 0 && op2 == 0) return control_;
    if (crn == 9 && crm == 1) return op2 == 0 ? dtcmReg_ : itcmReg_;
    return 0;
}

bool Arm9Bus::cp15Write(uint32_t crn, uint32_t crm, uint32_t op2, uint32_t v) {
    if (crn == 1 && crm == 0 && op2 == 0) { control_ = v; updateTcm(); return false; }
    if (crn == 9 && crm == 1) { (op2 == 0 ? dtcmReg_ : itcmReg_) = v; updateTcm(); return false; }
    if (crn == 7 && crm == 0 && op2 == 4) return true;  // wait for interrupt
    return false;  // caches, write buffer, MPU regions: not modelled
}

// ------------------------------------------------------------------ ARM7
uint8_t* Arm7Bus::region(uint32_t a, uint32_t& mask) {
    switch (a >> 24) {
        case 0x00: if (a < 0x4000) { mask = 0x3FFF; return m_.bios7.data(); } return nullptr;
        case 0x02: mask = 0x3FFFFF; return m_.mainRam.data();
        case 0x03:
            if (a >= 0x03800000) { mask = 0xFFFF; return m_.arm7Wram.data(); }
            switch (m_.wramcnt & 3) {
                case 0: mask = 0xFFFF; return m_.arm7Wram.data();
                case 1: mask = 0x3FFF; return m_.sharedWram.data();
                case 2: mask = 0x3FFF; return m_.sharedWram.data() + 0x4000;
                default: mask = 0x7FFF; return m_.sharedWram.data();
            }
        default: return nullptr;
    }
}

template <class T> T Arm7Bus::rd(uint32_t a) {
    if ((a >> 24) == 0x04) return io_ ? (T)io_->ioRead(7, a & ~(uint32_t)(sizeof(T) - 1), sizeof(T)) : (T)0;
    if ((a >> 24) == 0x06) return (T)m_.vram.read7(a, sizeof(T));
    uint32_t mask; uint8_t* p = region(a, mask);
    if (!p) { if (io_) io_->unmapped(7, a, false); return 0; }
    return load<T>(p, a & mask & ~(uint32_t)(sizeof(T) - 1));
}

template <class T> void Arm7Bus::wr(uint32_t a, uint32_t v) {
    if ((a >> 24) == 0x04) { if (io_) io_->ioWrite(7, a & ~(uint32_t)(sizeof(T) - 1), v, sizeof(T)); return; }
    if ((a >> 24) == 0x06) { m_.vram.write7(a, v, sizeof(T)); return; }
    uint32_t mask; uint8_t* p = region(a, mask);
    if (!p) { if (io_) io_->unmapped(7, a, true); return; }
    if (p == m_.bios7.data()) return;
    store<T>(p, a & mask & ~(uint32_t)(sizeof(T) - 1), (T)v);
}

uint32_t Arm7Bus::read8(uint32_t a) { uint32_t v = rd<uint8_t>(a); if (trace_) io_->traceMem(7, a, v, 1, false); return v; }
uint32_t Arm7Bus::read16(uint32_t a) { uint32_t v = rd<uint16_t>(a); if (trace_) io_->traceMem(7, a, v, 2, false); return v; }
uint32_t Arm7Bus::read32(uint32_t a) { uint32_t v = rd<uint32_t>(a); if (trace_) io_->traceMem(7, a, v, 4, false); return v; }
void Arm7Bus::write8(uint32_t a, uint32_t v) { if (trace_) io_->traceMem(7, a, v & 0xFF, 1, true); wr<uint8_t>(a, v); }
void Arm7Bus::write16(uint32_t a, uint32_t v) { if (trace_) io_->traceMem(7, a, v & 0xFFFF, 2, true); wr<uint16_t>(a, v); }
void Arm7Bus::write32(uint32_t a, uint32_t v) { if (trace_) io_->traceMem(7, a, v, 4, true); wr<uint32_t>(a, v); }

} // namespace dsemu
