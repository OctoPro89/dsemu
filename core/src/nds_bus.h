#pragma once
// DS memory map. Two views of the same hardware: Arm9Bus and Arm7Bus.
#include <cstdint>
#include <vector>
#include "arm_cpu.h"
#include "vram.h"

namespace dsemu {

struct NdsMemory {
    std::vector<uint8_t> mainRam = std::vector<uint8_t>(4 * 1024 * 1024);
    std::vector<uint8_t> sharedWram = std::vector<uint8_t>(32 * 1024);
    std::vector<uint8_t> arm7Wram = std::vector<uint8_t>(64 * 1024);
    std::vector<uint8_t> itcm = std::vector<uint8_t>(32 * 1024);
    std::vector<uint8_t> dtcm = std::vector<uint8_t>(16 * 1024);
    std::vector<uint8_t> palette = std::vector<uint8_t>(2 * 1024);
    Vram vram;
    std::vector<uint8_t> oam = std::vector<uint8_t>(2 * 1024);
    std::vector<uint8_t> bios9 = std::vector<uint8_t>(4 * 1024);
    std::vector<uint8_t> bios7 = std::vector<uint8_t>(16 * 1024);
    std::vector<uint8_t> io9 = std::vector<uint8_t>(0x2000);    // TODO(M3): real IO registers
    std::vector<uint8_t> io7 = std::vector<uint8_t>(0x2000);
    uint8_t wramcnt = 0;  // 0..3, shared WRAM allocation
};

// Everything in 0x04xxxxxx (hardware registers) and BIOS traps goes through this interface.
struct IIoHandler {
    virtual ~IIoHandler() = default;
    virtual uint32_t ioRead(int cpu, uint32_t addr, int size) = 0;           // cpu = 9 or 7
    virtual void ioWrite(int cpu, uint32_t addr, uint32_t value, int size) = 0;
    virtual bool hle(int cpu, ArmCpu& c, uint32_t id) = 0;
    virtual void onUndefined(int cpu, uint32_t pc, uint32_t opcode, bool thumb) { (void)cpu; (void)pc; (void)opcode; (void)thumb; }
    virtual void unmapped(int cpu, uint32_t addr, bool write) { (void)cpu; (void)addr; (void)write; }
    virtual void traceMem(int cpu, uint32_t addr, uint32_t value, int size, bool write) { (void)cpu; (void)addr; (void)value; (void)size; (void)write; }
};

class Arm9Bus : public IBus {
public:
    explicit Arm9Bus(NdsMemory& m) : m_(m) {}
    void setIo(IIoHandler* io) { io_ = io; }
    void setTrace(bool on) { trace_ = on; }
    bool hle(ArmCpu& c, uint32_t id) override { return io_ && io_->hle(9, c, id); }
    void onUndefined(uint32_t pc, uint32_t op, bool thumb) override { if (io_) io_->onUndefined(9, pc, op, thumb); }
    uint32_t dtcmBase() const { return dtcmReg_ & 0xFFFFF000u; }
    uint32_t read8(uint32_t a) override;
    uint32_t read16(uint32_t a) override;
    uint32_t read32(uint32_t a) override;
    void write8(uint32_t a, uint32_t v) override;
    void write16(uint32_t a, uint32_t v) override;
    void write32(uint32_t a, uint32_t v) override;

    uint32_t cp15Read(uint32_t crn, uint32_t crm, uint32_t op2) override;
    bool cp15Write(uint32_t crn, uint32_t crm, uint32_t op2, uint32_t v) override;
    bool highVectors() override { return control_ & (1u << 13); }

    // Direct-boot state (what the real BIOS leaves behind).
    void setupDirectBoot() { control_ = 0x00052078; dtcmReg_ = 0x027C000A; itcmReg_ = 0x00000020; updateTcm(); }

private:
    uint8_t* region(uint32_t a, uint32_t& mask);
    template <class T> T rd(uint32_t a);
    template <class T> void wr(uint32_t a, uint32_t v);

    NdsMemory& m_;
    IIoHandler* io_ = nullptr;
    bool trace_ = false;
    uint32_t control_ = 0x00000078, dtcmReg_ = 0, itcmReg_ = 0;
    // Cached from CP15 so the hot path is two compares: an address is in DTCM iff (a - dtcmLo_) < dtcmSize_.
    uint32_t dtcmLo_ = 0, dtcmSize_ = 0, itcmEnd_ = 0;
    void updateTcm();
};

class Arm7Bus : public IBus {
public:
    explicit Arm7Bus(NdsMemory& m) : m_(m) {}
    void setIo(IIoHandler* io) { io_ = io; }
    void setTrace(bool on) { trace_ = on; }
    bool hle(ArmCpu& c, uint32_t id) override { return io_ && io_->hle(7, c, id); }
    void onUndefined(uint32_t pc, uint32_t op, bool thumb) override { if (io_) io_->onUndefined(7, pc, op, thumb); }
    uint32_t read8(uint32_t a) override;
    uint32_t read16(uint32_t a) override;
    uint32_t read32(uint32_t a) override;
    void write8(uint32_t a, uint32_t v) override;
    void write16(uint32_t a, uint32_t v) override;
    void write32(uint32_t a, uint32_t v) override;

private:
    uint8_t* region(uint32_t a, uint32_t& mask);
    template <class T> T rd(uint32_t a);
    template <class T> void wr(uint32_t a, uint32_t v);
    NdsMemory& m_;
    IIoHandler* io_ = nullptr;
    bool trace_ = false;
};

} // namespace dsemu
