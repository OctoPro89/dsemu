#include "arm_cpu.h"

namespace dsemu {

namespace {
inline uint32_t ror(uint32_t v, unsigned n) { n &= 31; return n ? (v >> n) | (v << (32 - n)) : v; }
inline int popcount(uint32_t x) { int c = 0; while (x) { c += x & 1; x >>= 1; } return c; }
inline uint32_t clz32(uint32_t v) { uint32_t n = 0; if (!v) return 32; while (!(v & 0x80000000u)) { v <<= 1; n++; } return n; }
inline int32_t sx8(uint32_t v) { return (int32_t)(int8_t)v; }
inline int32_t sx16(uint32_t v) { return (int32_t)(int16_t)v; }
}

ArmCpu::ArmCpu(Arch arch, IBus& bus) : arch_(arch), v5_(arch == Arch::ARMv5TE), bus_(bus) {}

void ArmCpu::reset(uint32_t pc) {
    for (auto& x : r) x = 0;
    for (int i = 0; i < 6; i++) bankSp_[i] = bankLr_[i] = bankSpsr_[i] = 0;
    for (int i = 0; i < 5; i++) fiqR_[i] = usrR_[i] = 0;
    cpsr = 0xD3;
    irqLine = halted = false;
    r[15] = pc + 8;
}

// ---------------------------------------------------------------- modes / banking
int ArmCpu::modeIdx(uint32_t m) {
    switch (m & 0x1F) {
        case 0x11: return 1; case 0x12: return 2; case 0x13: return 3;
        case 0x17: return 4; case 0x1B: return 5; default: return 0;
    }
}

void ArmCpu::switchMode(uint32_t nm) {
    int o = modeIdx(cpsr), n = modeIdx(nm);
    if (o != n) {
        bankSp_[o] = r[13]; bankLr_[o] = r[14];
        if (o == 1) for (int i = 0; i < 5; i++) { fiqR_[i] = r[8 + i]; r[8 + i] = usrR_[i]; }
        r[13] = bankSp_[n]; r[14] = bankLr_[n];
        if (n == 1) for (int i = 0; i < 5; i++) { usrR_[i] = r[8 + i]; r[8 + i] = fiqR_[i]; }
    }
    cpsr = (cpsr & ~0x1Fu) | (nm & 0x1F);
}

void ArmCpu::setCpsr(uint32_t v) { switchMode(v & 0x1F); cpsr = v; }

uint32_t& ArmCpu::userReg(int k) {
    int m = modeIdx(cpsr);
    if (k >= 8 && k <= 12 && m == 1) return usrR_[k - 8];
    if (k == 13 && m != 0) return bankSp_[0];
    if (k == 14 && m != 0) return bankLr_[0];
    return r[k];
}

// ---------------------------------------------------------------- ALU helpers
uint32_t ArmCpu::addc(uint32_t a, uint32_t b, uint32_t cin, bool s) {
    uint64_t t = (uint64_t)a + b + cin;
    uint32_t res = (uint32_t)t;
    if (s) { setNZ(res); setC((t >> 32) & 1); setV((((a ^ res) & (b ^ res)) >> 31) & 1); }
    return res;
}

uint32_t ArmCpu::shift(unsigned type, uint32_t v, uint32_t amt, bool regForm, bool& carry) {
    switch (type) {
    case 0:  // LSL
        if (amt == 0) return v;
        if (amt < 32) { carry = (v >> (32 - amt)) & 1; return v << amt; }
        if (amt == 32) { carry = v & 1; return 0; }
        carry = false; return 0;
    case 1:  // LSR
        if (!regForm && amt == 0) amt = 32;
        if (amt == 0) return v;
        if (amt < 32) { carry = (v >> (amt - 1)) & 1; return v >> amt; }
        if (amt == 32) { carry = v >> 31; return 0; }
        carry = false; return 0;
    case 2:  // ASR
        if (!regForm && amt == 0) amt = 32;
        if (amt == 0) return v;
        if (amt < 32) { carry = ((int32_t)v >> (amt - 1)) & 1; return (uint32_t)((int32_t)v >> amt); }
        carry = v >> 31; return (uint32_t)((int32_t)v >> 31);
    default:  // ROR / RRX
        if (!regForm && amt == 0) { bool c = carry; carry = v & 1; return (v >> 1) | ((uint32_t)c << 31); }
        if (amt == 0) return v;
        amt &= 31;
        if (amt == 0) { carry = v >> 31; return v; }
        carry = (v >> (amt - 1)) & 1; return ror(v, amt);
    }
}

uint32_t ArmCpu::alu(unsigned op, uint32_t a, uint32_t b, bool sc, bool s) {
    uint32_t res = 0;
    switch (op) {
        case 0: case 8:  res = a & b; break;
        case 1: case 9:  res = a ^ b; break;
        case 12:         res = a | b; break;
        case 13:         res = b; break;
        case 14:         res = a & ~b; break;
        case 15:         res = ~b; break;
        case 2: case 10: return addc(a, ~b, 1, s);
        case 3:          return addc(b, ~a, 1, s);
        case 4: case 11: return addc(a, b, 0, s);
        case 5:          return addc(a, b, C(), s);
        case 6:          return addc(a, ~b, C(), s);
        case 7:          return addc(b, ~a, C(), s);
    }
    if (s) { setNZ(res); setC(sc); }
    return res;
}

int32_t ArmCpu::satAdd(int32_t a, int32_t b) {
    int64_t s = (int64_t)a + b;
    if (s > INT32_MAX) { cpsr |= kQ; return INT32_MAX; }
    if (s < INT32_MIN) { cpsr |= kQ; return INT32_MIN; }
    return (int32_t)s;
}
int32_t ArmCpu::satSub(int32_t a, int32_t b) {
    int64_t s = (int64_t)a - b;
    if (s > INT32_MAX) { cpsr |= kQ; return INT32_MAX; }
    if (s < INT32_MIN) { cpsr |= kQ; return INT32_MIN; }
    return (int32_t)s;
}

namespace {
// For each NZCV nibble, a 16-bit mask whose bit N says whether condition N passes.
constexpr uint16_t condMask(unsigned n) {
    bool N = n & 8, Z = n & 4, C = n & 2, V = n & 1;
    bool r[16] = {Z, !Z, C, !C, N, !N, V, !V, C && !Z, !C || Z, N == V, N != V, !Z && N == V, Z || N != V, true, true};
    uint16_t m = 0;
    for (int i = 0; i < 16; i++) if (r[i]) m |= (uint16_t)(1u << i);
    return m;
}
struct CondTable { uint16_t t[16]; constexpr CondTable() : t() { for (unsigned i = 0; i < 16; i++) t[i] = condMask(i); } };
constexpr CondTable kCond{};
}

inline bool ArmCpu::condPass(uint32_t c) const { return (kCond.t[cpsr >> 28] >> c) & 1; }

// ---------------------------------------------------------------- control flow / exceptions
void ArmCpu::branchX(uint32_t t) {
    if (t & 1) { cpsr |= kT; branchThumb(t); }
    else { cpsr &= ~kT; branchARM(t); }
}

void ArmCpu::exception(uint32_t mode, uint32_t vec, uint32_t lr, bool maskF) {
    uint32_t old = cpsr;
    switchMode(mode);
    spsr() = old;
    cpsr = (cpsr & ~kT) | kI | (maskF ? kF : 0);
    r[14] = lr;
    branchARM((bus_.highVectors() ? 0xFFFF0000u : 0u) + vec);
}

void ArmCpu::undefined() {
    bus_.onUndefined(cpsr & kT ? r[15] - 4 : r[15] - 8, curOpcode_, cpsr & kT);
    exception(0x1B, 0x04, cpsr & kT ? r[15] - 2 : r[15] - 4, false);
}
void ArmCpu::swi() { exception(0x13, 0x08, cpsr & kT ? r[15] - 2 : r[15] - 4, false); }
void ArmCpu::enterIrq() { exception(0x12, 0x18, cpsr & kT ? r[15] : r[15] - 4, false); }

void ArmCpu::returnFromException(uint32_t newPc) {
    setCpsr(spsr());
    if (cpsr & kT) branchThumb(newPc); else branchARM(newPc);
}

int ArmCpu::step() {
    if (halted && (irqLine || wakeLine)) halted = false;
    if (irqLine && !(cpsr & kI)) enterIrq();
    if (halted) return 1;
    branched_ = false;
    if (cpsr & kT) {
        uint32_t i = bus_.read16((r[15] - 4) & ~1u);
        curOpcode_ = i;
        execThumb(i);
        if (!branched_) r[15] += 2;
    } else {
        uint32_t i = bus_.read32((r[15] - 8) & ~3u);
        curOpcode_ = i;
        execArm(i);
        if (!branched_) r[15] += 4;
    }
    return 1;  // TODO(M3): real cycle timing
}

// ---------------------------------------------------------------- memory helpers
uint32_t ArmCpu::ldr32(uint32_t a) { return ror(bus_.read32(a & ~3u), (a & 3) * 8); }
uint32_t ArmCpu::ldrh(uint32_t a) {
    uint32_t v = bus_.read16(a & ~1u);
    return (!v5_ && (a & 1)) ? ror(v, 8) : v;
}
uint32_t ArmCpu::ldrsh(uint32_t a) {
    if (!v5_ && (a & 1)) return (uint32_t)sx8(bus_.read8(a));  // ARM7TDMI quirk
    return (uint32_t)sx16(bus_.read16(a & ~1u));
}

void ArmCpu::blockTransfer(int rn, uint32_t list, bool load, bool pre, bool up, bool wb, bool s) {
    uint32_t base = r[rn];
    bool empty = list == 0;
    uint32_t total = empty ? 16 : (uint32_t)popcount(list);
    uint32_t start, wbv;
    if (up) { start = pre ? base + 4 : base; wbv = base + 4 * total; }
    else    { start = pre ? base - 4 * total : base - 4 * total + 4; wbv = base - 4 * total; }
    bool pcLoaded = false; uint32_t pcVal = 0;
    bool userBank = s && !(load && (list & 0x8000));
    bool storeNewBase = wb && !load && !v5_ && (list >> rn & 1) && (list & ((1u << rn) - 1)) != 0;
    uint32_t a = start & ~3u;

    if (empty) {
        if (!v5_) {  // ARM7TDMI transfers only r15 when the list is empty
            if (load) { pcLoaded = true; pcVal = bus_.read32(a); }
            else bus_.write32(a, r[15] + 4);
        }
    } else {
        for (int k = 0; k < 16; k++) {
            if (!(list >> k & 1)) continue;
            if (load) {
                uint32_t v = bus_.read32(a);
                if (k == 15) { pcLoaded = true; pcVal = v; }
                else (userBank ? userReg(k) : r[k]) = v;
            } else {
                uint32_t v = (userBank ? userReg(k) : r[k]);
                if (k == 15) v = r[15] + 4;
                else if (k == rn && storeNewBase) v = wbv;
                bus_.write32(a, v);
            }
            a += 4;
        }
    }
    if (wb && !(load && (list >> rn & 1))) r[rn] = wbv;
    if (pcLoaded) {
        if (s) {
            setCpsr(spsr());
            if (cpsr & kT) branchThumb(pcVal); else branchARM(pcVal);
        } else if (v5_) branchX(pcVal);
        else if (cpsr & kT) branchThumb(pcVal);
        else branchARM(pcVal);
    }
}

// ---------------------------------------------------------------- ARM
void ArmCpu::execArm(uint32_t i) {
    uint32_t cond = i >> 28;
    if (cond == 0xF) {
        if (!v5_) return;  // ARMv4: NV condition, never executes
        if (((i >> 25) & 7) == 5) {  // BLX immediate
            int32_t off = ((int32_t)(i << 8) >> 6) + ((i >> 24 & 1) ? 2 : 0);
            r[14] = r[15] - 4;
            cpsr |= kT;
            branchThumb(r[15] + off);
        } else if ((i & 0xFD70F000u) == 0xF550F000u) {
            // PLD: no-op
        } else undefined();
        return;
    }
    if (!condPass(cond)) return;

    switch ((i >> 25) & 7) {
    case 0:
        if ((i & 0x0FFFFFF0) == 0x012FFF10) { branchX(r[i & 15]); return; }                       // BX
        if (v5_ && (i & 0x0FFFFFF0) == 0x012FFF30) { uint32_t t = r[i & 15]; r[14] = r[15] - 4; branchX(t); return; }  // BLX reg
        if (v5_ && (i & 0x0FFF0FF0) == 0x016F0F10) { r[(i >> 12) & 15] = clz32(r[i & 15]); return; }   // CLZ
        if (v5_ && (i & 0x0F900FF0) == 0x01000050) {                                                // QADD/QSUB/QDADD/QDSUB
            int32_t m = (int32_t)r[i & 15], n = (int32_t)r[(i >> 16) & 15];
            int32_t res;
            switch ((i >> 21) & 3) {
                case 0: res = satAdd(m, n); break;
                case 1: res = satSub(m, n); break;
                case 2: res = satAdd(m, satAdd(n, n)); break;
                default: res = satSub(m, satAdd(n, n)); break;
            }
            r[(i >> 12) & 15] = (uint32_t)res; return;
        }
        if ((i & 0xFFF000F0) == 0xE1200070) { if (v5_) undefined(); else undefined(); return; }     // BKPT (no debugger: trap)
        if (v5_ && (i & 0x0F900090) == 0x01000080) { armDspMultiply(i); return; }
        if ((i & 0x90) == 0x90) {
            if ((i & 0x60) == 0) {
                if ((i & 0x0FC000F0) == 0x00000090 || (i & 0x0F8000F0) == 0x00800090) { armMultiply(i); return; }
                if ((i & 0x0FB00FF0) == 0x01000090) {  // SWP / SWPB
                    int rn = (i >> 16) & 15, rd = (i >> 12) & 15, rm = i & 15;
                    uint32_t a = r[rn], src = r[rm], v;
                    if (i & (1 << 22)) { v = bus_.read8(a); bus_.write8(a, src); }
                    else { v = ldr32(a); bus_.write32(a & ~3u, src); }
                    r[rd] = v; return;
                }
                undefined(); return;
            }
            armHalf(i); return;
        }
        if ((i & 0x01900000) == 0x01000000) {  // MRS / MSR register
            if ((i & 0x0FBF0FFF) == 0x010F0000) { r[(i >> 12) & 15] = (i & (1 << 22)) ? spsr() : cpsr; return; }
            if ((i & 0x0FB0FFF0) == 0x0120F000) { armMsr(i, r[i & 15]); return; }
            undefined(); return;
        }
        armDataProc(i); return;
    case 1:
        if ((i & 0x01900000) == 0x01000000) {
            if ((i & 0x0FB0F000) == 0x0320F000) { armMsr(i, ror(i & 0xFF, ((i >> 8) & 15) * 2)); return; }
            undefined(); return;
        }
        armDataProc(i); return;
    case 2: armSingle(i); return;
    case 3:
        if (i & 0x10) {
            if ((i & 0xFFF000F0) == 0xE7F000F0) {  // HLE trap (see IBus::hle)
                if (bus_.hle(*this, (i >> 8) & 0xFFF)) branched_ = true;  // repeat: leave r15 untouched
                return;
            }
            undefined(); return;
        }
        armSingle(i); return;
    case 4: blockTransfer((i >> 16) & 15, i & 0xFFFF, i & (1 << 20), i & (1 << 24), i & (1 << 23), i & (1 << 21), i & (1 << 22)); return;
    case 5: {
        int32_t off = (int32_t)(i << 8) >> 6;
        if (i & (1 << 24)) r[14] = r[15] - 4;
        branchARM(r[15] + off); return;
    }
    case 6: undefined(); return;
    default:
        if (i & (1 << 24)) swi(); else armCoproc(i);
        return;
    }
}

void ArmCpu::armDataProc(uint32_t i) {
    bool I = i & (1 << 25), S = i & (1 << 20);
    unsigned op = (i >> 21) & 15;
    int rn = (i >> 16) & 15, rd = (i >> 12) & 15;
    uint32_t a = r[rn], b;
    bool carry = C();
    if (I) {
        unsigned rot = ((i >> 8) & 15) * 2;
        b = ror(i & 0xFF, rot);
        if (rot) carry = b >> 31;
    } else {
        int rm = i & 15; uint32_t v = r[rm]; unsigned type = (i >> 5) & 3;
        if (i & 0x10) {  // register-specified shift: PC reads as instr+12
            if (rm == 15) v += 4;
            if (rn == 15) a += 4;
            b = shift(type, v, r[(i >> 8) & 15] & 0xFF, true, carry);
        } else b = shift(type, v, (i >> 7) & 31, false, carry);
    }
    bool test = op >= 8 && op <= 11;
    if (rd == 15 && S && !test) {
        uint32_t res = alu(op, a, b, carry, false);
        setCpsr(spsr());
        if (cpsr & kT) branchThumb(res); else branchARM(res);
        return;
    }
    uint32_t res = alu(op, a, b, carry, S);
    if (!test) { if (rd == 15) branchARM(res); else r[rd] = res; }
}

void ArmCpu::armMsr(uint32_t i, uint32_t value) {
    uint32_t mask = 0;
    if (i & (1 << 16)) mask |= 0x000000FF;
    if (i & (1 << 17)) mask |= 0x0000FF00;
    if (i & (1 << 18)) mask |= 0x00FF0000;
    if (i & (1 << 19)) mask |= 0xFF000000;
    if (i & (1 << 22)) {
        if (modeIdx(cpsr) != 0) spsr() = (spsr() & ~mask) | (value & mask);
    } else {
        if ((cpsr & 0x1F) == 0x10) mask &= 0xF0000000;  // user mode: flags only
        mask &= ~kT;
        setCpsr((cpsr & ~mask) | (value & mask));
    }
}

void ArmCpu::armSingle(uint32_t i) {
    bool I = i & (1 << 25), P = i & (1 << 24), U = i & (1 << 23), B = i & (1 << 22), W = i & (1 << 21), L = i & (1 << 20);
    int rn = (i >> 16) & 15, rd = (i >> 12) & 15;
    uint32_t off;
    if (!I) off = i & 0xFFF;
    else { bool c = C(); off = shift((i >> 5) & 3, r[i & 15], (i >> 7) & 31, false, c); }
    uint32_t base = r[rn];
    uint32_t withOff = U ? base + off : base - off;
    uint32_t addr = P ? withOff : base;
    bool wb = !P || W;
    if (L) {
        uint32_t v = B ? bus_.read8(addr) : ldr32(addr);
        if (wb && rn != rd) r[rn] = withOff;
        if (rd == 15) { if (v5_ && !B) branchX(v); else branchARM(v); }
        else r[rd] = v;
    } else {
        uint32_t v = r[rd];
        if (rd == 15) v += 4;
        if (B) bus_.write8(addr, v); else bus_.write32(addr & ~3u, v);
        if (wb) r[rn] = withOff;
    }
}

void ArmCpu::armHalf(uint32_t i) {
    bool P = i & (1 << 24), U = i & (1 << 23), Imm = i & (1 << 22), W = i & (1 << 21), L = i & (1 << 20);
    int rn = (i >> 16) & 15, rd = (i >> 12) & 15;
    unsigned sh = (i >> 5) & 3;
    uint32_t off = Imm ? (((i >> 4) & 0xF0) | (i & 0xF)) : r[i & 15];
    uint32_t base = r[rn];
    uint32_t withOff = U ? base + off : base - off;
    uint32_t addr = P ? withOff : base;
    bool wb = !P || W;
    if (!L && sh >= 2) {  // LDRD / STRD (ARMv5TE)
        if (!v5_ || (rd & 1) || rd == 14) { undefined(); return; }
        uint32_t a = addr & ~3u;
        if (sh == 2) { r[rd] = bus_.read32(a); r[rd + 1] = bus_.read32(a + 4); }
        else { bus_.write32(a, r[rd]); bus_.write32(a + 4, r[rd + 1]); }
        if (wb && !(sh == 2 && (rn == rd || rn == rd + 1))) r[rn] = withOff;
        return;
    }
    if (L) {
        uint32_t v;
        switch (sh) {
            case 1: v = ldrh(addr); break;
            case 2: v = (uint32_t)sx8(bus_.read8(addr)); break;
            default: v = ldrsh(addr); break;
        }
        if (wb && rn != rd) r[rn] = withOff;
        if (rd == 15) branchARM(v); else r[rd] = v;
    } else {
        uint32_t v = r[rd]; if (rd == 15) v += 4;
        bus_.write16(addr & ~1u, v);
        if (wb) r[rn] = withOff;
    }
}

void ArmCpu::armMultiply(uint32_t i) {
    bool S = i & (1 << 20), acc = i & (1 << 21);
    int rm = i & 15, rs = (i >> 8) & 15;
    if (i & (1 << 23)) {  // long
        bool sgn = i & (1 << 22);
        int hi = (i >> 16) & 15, lo = (i >> 12) & 15;
        uint64_t res = sgn ? (uint64_t)((int64_t)(int32_t)r[rm] * (int32_t)r[rs]) : (uint64_t)r[rm] * r[rs];
        if (acc) res += ((uint64_t)r[hi] << 32) | r[lo];
        r[lo] = (uint32_t)res; r[hi] = (uint32_t)(res >> 32);
        if (S) cpsr = (cpsr & ~(kN | kZ)) | ((res >> 63) ? kN : 0) | (res == 0 ? kZ : 0);
    } else {
        int rd = (i >> 16) & 15, rn = (i >> 12) & 15;
        uint32_t res = r[rm] * r[rs];
        if (acc) res += r[rn];
        r[rd] = res;
        if (S) setNZ(res);
    }
}

void ArmCpu::armDspMultiply(uint32_t i) {
    bool x = i & 0x20, y = i & 0x40;
    int rd = (i >> 16) & 15, rn = (i >> 12) & 15, rs = (i >> 8) & 15, rm = i & 15;
    auto half = [](uint32_t v, bool hi) { return sx16(hi ? v >> 16 : v); };
    switch ((i >> 21) & 3) {
    case 0: {  // SMLAxy
        int64_t sum = (int64_t)(half(r[rm], x) * half(r[rs], y)) + (int32_t)r[rn];
        if (sum != (int32_t)sum) cpsr |= kQ;
        r[rd] = (uint32_t)sum; break;
    }
    case 1: {  // SMLAWy / SMULWy
        int64_t prod = ((int64_t)(int32_t)r[rm] * half(r[rs], y)) >> 16;
        if (!x) {
            int64_t sum = prod + (int32_t)r[rn];
            if (sum != (int32_t)sum) cpsr |= kQ;
            r[rd] = (uint32_t)sum;
        } else r[rd] = (uint32_t)prod;
        break;
    }
    case 2: {  // SMLALxy: rd = RdHi, rn = RdLo
        int64_t prod = (int64_t)half(r[rm], x) * half(r[rs], y);
        uint64_t acc = (((uint64_t)r[rd] << 32) | r[rn]) + (uint64_t)prod;
        r[rn] = (uint32_t)acc; r[rd] = (uint32_t)(acc >> 32); break;
    }
    default:  // SMULxy
        r[rd] = (uint32_t)(half(r[rm], x) * half(r[rs], y)); break;
    }
}

void ArmCpu::armCoproc(uint32_t i) {
    if (!v5_ || ((i >> 8) & 15) != 15 || !(i & 0x10)) { undefined(); return; }
    uint32_t crn = (i >> 16) & 15, crm = i & 15, op2 = (i >> 5) & 7;
    int rd = (i >> 12) & 15;
    if (i & (1 << 20)) {  // MRC
        uint32_t v = bus_.cp15Read(crn, crm, op2);
        if (rd == 15) cpsr = (cpsr & 0x0FFFFFFF) | (v & 0xF0000000);
        else r[rd] = v;
    } else {  // MCR
        uint32_t v = r[rd]; if (rd == 15) v += 4;
        if (bus_.cp15Write(crn, crm, op2, v)) halted = true;
    }
}

// ---------------------------------------------------------------- Thumb
void ArmCpu::execThumb(uint32_t i) {
    switch (i >> 11) {
    case 0: case 1: case 2: {  // format 1: shift by immediate
        unsigned type = (i >> 11) & 3;
        bool c = C();
        uint32_t res = shift(type, r[(i >> 3) & 7], (i >> 6) & 31, false, c);
        r[i & 7] = res; setNZ(res); setC(c);
        return;
    }
    case 3: {  // format 2: add/sub
        uint32_t b = (i & 0x400) ? ((i >> 6) & 7) : r[(i >> 6) & 7];
        uint32_t a = r[(i >> 3) & 7];
        r[i & 7] = (i & 0x200) ? addc(a, ~b, 1, true) : addc(a, b, 0, true);
        return;
    }
    case 4: case 5: case 6: case 7: {  // format 3: mov/cmp/add/sub imm8
        int rd = (i >> 8) & 7; uint32_t imm = i & 0xFF;
        switch ((i >> 11) & 3) {
            case 0: r[rd] = imm; setNZ(imm); break;
            case 1: addc(r[rd], ~imm, 1, true); break;
            case 2: r[rd] = addc(r[rd], imm, 0, true); break;
            default: r[rd] = addc(r[rd], ~imm, 1, true); break;
        }
        return;
    }
    case 8: {
        if ((i & 0xFC00) == 0x4000) {  // format 4: ALU
            unsigned op = (i >> 6) & 15; int rd = i & 7; uint32_t rs = r[(i >> 3) & 7], rdv = r[rd];
            bool c = C(); uint32_t res;
            switch (op) {
                case 0: r[rd] = alu(0, rdv, rs, c, true); break;
                case 1: r[rd] = alu(1, rdv, rs, c, true); break;
                case 2: case 3: case 4: case 7: {
                    unsigned type = op == 2 ? 0 : op == 3 ? 1 : op == 4 ? 2 : 3;
                    res = shift(type, rdv, rs & 0xFF, true, c);
                    r[rd] = res; setNZ(res); setC(c); break;
                }
                case 5: r[rd] = alu(5, rdv, rs, c, true); break;
                case 6: r[rd] = alu(6, rdv, rs, c, true); break;
                case 8: alu(8, rdv, rs, c, true); break;
                case 9: r[rd] = addc(0, ~rs, 1, true); break;  // NEG
                case 10: alu(10, rdv, rs, c, true); break;
                case 11: alu(11, rdv, rs, c, true); break;
                case 12: r[rd] = alu(12, rdv, rs, c, true); break;
                case 13: res = rdv * rs; r[rd] = res; setNZ(res); break;  // MUL
                case 14: r[rd] = alu(14, rdv, rs, c, true); break;
                default: r[rd] = alu(15, rdv, rs, c, true); break;
            }
            return;
        }
        // format 5: hi register operations / BX / BLX
        int rd = (i & 7) | ((i >> 4) & 8), rs = (i >> 3) & 15;
        uint32_t vs = r[rs];
        switch ((i >> 8) & 3) {
            case 0: { uint32_t v = r[rd] + vs; if (rd == 15) branchThumb(v); else r[rd] = v; break; }
            case 1: addc(r[rd], ~vs, 1, true); break;
            case 2: if (rd == 15) branchThumb(vs); else r[rd] = vs; break;
            default:
                if (i & 0x80) { if (!v5_) { undefined(); break; } r[14] = (r[15] - 2) | 1; }
                branchX(vs);
                break;
        }
        return;
    }
    case 9: {  // format 6: LDR PC-relative
        r[(i >> 8) & 7] = bus_.read32(((r[15]) & ~3u) + ((i & 0xFF) << 2));
        return;
    }
    case 10: case 11: {  // formats 7/8: load/store with register offset
        uint32_t a = r[(i >> 3) & 7] + r[(i >> 6) & 7]; int rd = i & 7;
        if (!(i & 0x200)) {
            switch ((i >> 10) & 3) {
                case 0: bus_.write32(a & ~3u, r[rd]); break;
                case 1: bus_.write8(a, r[rd]); break;
                case 2: r[rd] = ldr32(a); break;
                default: r[rd] = bus_.read8(a); break;
            }
        } else {
            switch ((i >> 10) & 3) {
                case 0: bus_.write16(a & ~1u, r[rd]); break;
                case 1: r[rd] = (uint32_t)sx8(bus_.read8(a)); break;
                case 2: r[rd] = ldrh(a); break;
                default: r[rd] = ldrsh(a); break;
            }
        }
        return;
    }
    case 12: case 13: case 14: case 15: {  // format 9: load/store immediate word/byte
        bool B = i & 0x1000, L = i & 0x800; uint32_t off = (i >> 6) & 31; int rd = i & 7;
        uint32_t a = r[(i >> 3) & 7] + (B ? off : off << 2);
        if (L) r[rd] = B ? bus_.read8(a) : ldr32(a);
        else if (B) bus_.write8(a, r[rd]); else bus_.write32(a & ~3u, r[rd]);
        return;
    }
    case 16: case 17: {  // format 10: halfword immediate
        uint32_t a = r[(i >> 3) & 7] + (((i >> 6) & 31) << 1); int rd = i & 7;
        if (i & 0x800) r[rd] = ldrh(a); else bus_.write16(a & ~1u, r[rd]);
        return;
    }
    case 18: case 19: {  // format 11: SP-relative
        int rd = (i >> 8) & 7; uint32_t a = r[13] + ((i & 0xFF) << 2);
        if (i & 0x800) r[rd] = ldr32(a); else bus_.write32(a & ~3u, r[rd]);
        return;
    }
    case 20: case 21: {  // format 12: ADD rd, PC/SP, #imm
        int rd = (i >> 8) & 7; uint32_t imm = (i & 0xFF) << 2;
        r[rd] = (i & 0x800) ? r[13] + imm : (r[15] & ~3u) + imm;
        return;
    }
    case 22: case 23: {
        if ((i & 0xFF00) == 0xB000) {  // format 13: ADD/SUB SP
            uint32_t imm = (i & 0x7F) << 2;
            r[13] = (i & 0x80) ? r[13] - imm : r[13] + imm; return;
        }
        if ((i & 0xF600) == 0xB400) {  // format 14: PUSH / POP
            uint32_t list = i & 0xFF; bool L = i & 0x800;
            if (i & 0x100) list |= L ? 0x8000 : 0x4000;
            if (L) blockTransfer(13, list, true, false, true, true, false);
            else blockTransfer(13, list, false, true, false, true, false);
            return;
        }
        undefined();  // BKPT and unallocated encodings
        return;
    }
    case 24: case 25:  // format 15: LDMIA / STMIA
        blockTransfer((i >> 8) & 7, i & 0xFF, i & 0x800, false, true, true, false);
        return;
    case 26: case 27: {  // format 16/17: conditional branch / SWI
        unsigned cond = (i >> 8) & 15;
        if (cond == 15) { swi(); return; }
        if (cond == 14) { undefined(); return; }
        if (condPass(cond)) branchThumb(r[15] + (uint32_t)(sx8(i) * 2));
        return;
    }
    case 28:  // format 18: unconditional branch
        branchThumb(r[15] + (uint32_t)(((int32_t)(i << 21)) >> 20));
        return;
    case 29:  // BLX suffix (ARMv5)
        if (!v5_) { undefined(); return; }
        { uint32_t t = (r[14] + ((i & 0x7FF) << 1)) & ~3u; r[14] = (r[15] - 2) | 1; cpsr &= ~kT; branchARM(t); }
        return;
    case 30:  // BL prefix
        r[14] = r[15] + (uint32_t)(((int32_t)(i << 21)) >> 9);
        return;
    default: {  // 31: BL suffix
        uint32_t t = r[14] + ((i & 0x7FF) << 1);
        r[14] = (r[15] - 2) | 1;
        branchThumb(t);
        return;
    }
    }
}

} // namespace dsemu
