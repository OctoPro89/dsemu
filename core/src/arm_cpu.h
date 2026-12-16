#pragma once
// ARM interpreter covering both DS CPUs:
//   ARM7TDMI  (ARMv4T)  - Arch::ARMv4T
//   ARM946E-S (ARMv5TE) - Arch::ARMv5TE  (adds CLZ, BLX, saturating/DSP multiply, LDRD/STRD, CP15)
// Pure C++17, no OS dependencies. Assumes a little-endian host (x86, ARM64, wasm all are).
#include <cstdint>

namespace dsemu {

class ArmCpu;

// Memory + coprocessor interface the CPU talks to. One instance per CPU.
class IBus {
public:
    virtual ~IBus() = default;
    virtual uint32_t read8(uint32_t addr) = 0;
    virtual uint32_t read16(uint32_t addr) = 0;   // addr is halfword-aligned by the CPU
    virtual uint32_t read32(uint32_t addr) = 0;   // addr is word-aligned by the CPU
    virtual void write8(uint32_t addr, uint32_t v) = 0;
    virtual void write16(uint32_t addr, uint32_t v) = 0;
    virtual void write32(uint32_t addr, uint32_t v) = 0;

    // CP15 (ARM9 only). cp15Write returns true if the CPU should halt until an interrupt.
    virtual uint32_t cp15Read(uint32_t /*crn*/, uint32_t /*crm*/, uint32_t /*op2*/) { return 0; }
    virtual bool cp15Write(uint32_t /*crn*/, uint32_t /*crm*/, uint32_t /*op2*/, uint32_t /*v*/) { return false; }
    virtual bool highVectors() { return false; }

    // HLE trap: executed when the CPU hits the instruction 0xE7F000F0 | (id << 8) (an architecturally
    // undefined encoding that our built-in BIOS stubs use). Return true to re-execute the trap
    // instruction instead of advancing (used for blocking calls such as IntrWait).
    virtual bool hle(ArmCpu& /*cpu*/, uint32_t /*id*/) { return false; }

    // Diagnostics: an undefined-instruction exception is about to be taken (pc = instruction address)
    virtual void onUndefined(uint32_t /*pc*/, uint32_t /*opcode*/, bool /*thumb*/) {}
};

class ArmCpu {
public:
    enum class Arch { ARMv4T, ARMv5TE };

    ArmCpu(Arch arch, IBus& bus);

    void reset(uint32_t pc);          // SVC mode, IRQ/FIQ masked, ARM state, all regs 0
    int step();                        // execute one instruction (or idle one cycle if halted); returns cycles

    uint32_t cpsrValue() const { return cpsr; }
    void setCpsr(uint32_t v);          // switches register banks when the mode changes
    uint32_t pc() const { return r[15] - (cpsr & kT ? 4 : 8); }  // address of next instruction
    bool thumb() const { return cpsr & kT; }

    uint32_t r[16] = {};               // r[15] holds (next instruction address + 8 ARM / + 4 Thumb)
    bool irqLine = false;              // asserted by the interrupt controller (IME && IE & IF)
    bool wakeLine = false;             // IE & IF != 0: wakes a halted CPU even when IME=0 or CPSR.I is set
    bool halted = false;

    // Used by HLE BIOS code.
    uint32_t spsrValue() { return spsr(); }
    void returnFromException(uint32_t newPc);   // CPSR = SPSR, then branch (honours the restored T bit)
    void setIrqDisabled(bool d) { cpsr = d ? (cpsr | kI) : (cpsr & ~kI); }

    static constexpr uint32_t kN = 1u << 31, kZ = 1u << 30, kC = 1u << 29, kV = 1u << 28, kQ = 1u << 27;
    static constexpr uint32_t kI = 0x80, kF = 0x40, kT = 0x20;

private:
    Arch arch_;
    bool v5_;
    IBus& bus_;
    uint32_t cpsr = 0xD3;
    bool branched_ = false;
    uint32_t curOpcode_ = 0;

    // Banked registers. Index: 0=usr/sys 1=fiq 2=irq 3=svc 4=abt 5=und
    uint32_t bankSp_[6] = {}, bankLr_[6] = {}, bankSpsr_[6] = {};
    uint32_t fiqR_[5] = {}, usrR_[5] = {};

    static int modeIdx(uint32_t mode);
    void switchMode(uint32_t newMode);
    uint32_t& userReg(int k);
    uint32_t& spsr() { return bankSpsr_[modeIdx(cpsr)]; }

    // Flags / ALU
    bool C() const { return cpsr & kC; }
    void setNZ(uint32_t v) { cpsr = (cpsr & ~(kN | kZ)) | (v & kN) | (v == 0 ? kZ : 0); }
    void setC(bool c) { cpsr = (cpsr & ~kC) | (c ? kC : 0); }
    void setV(bool v) { cpsr = (cpsr & ~kV) | (v ? kV : 0); }
    uint32_t addc(uint32_t a, uint32_t b, uint32_t cin, bool s);
    uint32_t shift(unsigned type, uint32_t v, uint32_t amt, bool regForm, bool& carry);
    uint32_t alu(unsigned op, uint32_t a, uint32_t b, bool shifterCarry, bool s);
    int32_t satAdd(int32_t a, int32_t b);
    int32_t satSub(int32_t a, int32_t b);

    // Control flow
    void branchARM(uint32_t t) { r[15] = (t & ~3u) + 8; branched_ = true; }
    void branchThumb(uint32_t t) { r[15] = (t & ~1u) + 4; branched_ = true; }
    void branchX(uint32_t t);
    void exception(uint32_t mode, uint32_t vec, uint32_t lr, bool maskF);
    void undefined();
    void swi();
    void enterIrq();

    // Memory helpers with ARM alignment behaviour
    uint32_t ldr32(uint32_t a);
    uint32_t ldrh(uint32_t a);
    uint32_t ldrsh(uint32_t a);
    void blockTransfer(int rn, uint32_t list, bool load, bool pre, bool up, bool wb, bool s);

    void execArm(uint32_t i);
    void armDataProc(uint32_t i);
    void armSingle(uint32_t i);
    void armHalf(uint32_t i);
    void armMultiply(uint32_t i);
    void armDspMultiply(uint32_t i);
    void armMsr(uint32_t i, uint32_t value);
    void armCoproc(uint32_t i);
    void execThumb(uint32_t i);
    bool condPass(uint32_t cond) const;
};

} // namespace dsemu
