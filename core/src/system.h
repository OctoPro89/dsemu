#pragma once
#include "dsemu/diag.h"
// The whole DS: memory, both CPUs, and the hardware that glues them together.
// Time base: 1 unit = 1 ARM9 cycle (67.028 MHz). The ARM7 and the timers run at half that.
#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <unordered_map>
#include <vector>
#include "arm_cpu.h"
#include "backup.h"
#include "dsemu/rom.h"
#include "gpu2d.h"
#include "gpu3d.h"
#include "nds_bus.h"
#include "rtc.h"
#include "spi.h"
#include "spu.h"

namespace dsemu {

class NdsSystem : public IIoHandler {
public:
    NdsSystem();

    NdsMemory mem;
    Arm9Bus bus9{mem};
    Arm7Bus bus7{mem};
    ArmCpu cpu9{ArmCpu::Arch::ARMv5TE, bus9};
    ArmCpu cpu7{ArmCpu::Arch::ARMv4T, bus7};

    // --- setup
    bool installRealBios(const std::vector<uint8_t>& arm9, const std::vector<uint8_t>& arm7);  // 4096 / 16384 bytes
    bool usingRealBios() const { return realBios_; }
    void loadCartridge(std::vector<uint8_t> rom, const RomHeader& hdr);  // also performs direct boot

    // --- execution
    void runFrame();                 // until the LCD wraps back to line 0
    void runCycles(uint64_t units);  // for tests
    uint64_t now() const { return now_; }

    // --- input (DS KEYINPUT bit layout: A,B,Select,Start,Right,Left,Up,Down,R,L = bits 0..9; X,Y = bits 10,11)
    void setKeys(uint16_t pressed, bool touching, int touchX = 0, int touchY = 0) {
        keys_ = pressed; touching_ = touching; spi_.setTouch(touching, touchX, touchY);
    }

    // --- saves (call before loadCartridge): existing save bytes and/or an explicit chip override
    void setSaveData(std::vector<uint8_t> d) { pendingSave_ = std::move(d); }
    void setSaveOverride(BackupChip::Kind k, size_t size) { overrideSet_ = true; overrideKind_ = k; overrideSize_ = size; }
    BackupChip& backup() { return backup_; }

    // --- audio: stereo int16 frames at Spu::kSampleRate; returns frames copied
    size_t readAudio(int16_t* out, size_t frames);
    void setRtcLocalTime(int y, int mo, int d, int h, int mi, int s) { rtc_.setLocalTime(y, mo, d, h, mi, s); }

    std::function<void(const std::string&)> log;

    // --- IIoHandler
    uint32_t ioRead(int cpu, uint32_t addr, int size) override;
    void ioWrite(int cpu, uint32_t addr, uint32_t value, int size) override;
    bool hle(int cpu, ArmCpu& c, uint32_t id) override;
    void onUndefined(int cpu, uint32_t pc, uint32_t opcode, bool thumb) override;
    void unmapped(int cpu, uint32_t addr, bool write) override;
    void traceMem(int cpu, uint32_t addr, uint32_t value, int size, bool write) override;

    // Human-readable state dump for debugging hangs: CPU state, hot spots, recent I/O, warnings.
    std::string diagnose();

    // --- interrupt sources (bit numbers match IE/IF)
    enum Irq { IrqVBlank = 0, IrqHBlank = 1, IrqVCount = 2, IrqTimer0 = 3, IrqDma0 = 8, IrqIpcSync = 16,
               IrqIpcSendEmpty = 17, IrqIpcRecvNotEmpty = 18, IrqCartDone = 19 };
    void raiseIrq(int c, int bit);   // c: 0 = ARM9, 1 = ARM7

    int vcount() const { return vcount_; }

    // --- video: 256x192 RGBA (0xAABBGGRR) per 2D engine; POWCNT1 bit 15 decides which one is on the top screen
    const uint32_t* framebuffer(int engine) const { return gpu2d_.framebuffer(engine); }
    int topEngine() const { return (mem.io9[0x305] & 0x80) ? 0 : 1; }

private:
    // ---- scheduler
    enum Ev { EvHBlank, EvLineEnd, EvSound, EvProf, EvDmaIrq, EvTimer, EvCount = EvTimer + 8 };
    uint8_t dmaIrqPend_[2] = {0, 0};   // DMA-complete IRQs waiting out the transfer time (see runDma)
    uint64_t evt_[EvCount];
    uint64_t now_ = 0, lineStart_ = 0, stopAt_ = ~0ull;
    bool frameDone_ = false;
    void runSlice();
    void processEvents();

    // ---- LCD timing
    int vcount_ = 0;
    bool vblankFlag_ = false, hblankFlag_ = false, vmatchFlag_[2] = {false, false};
    uint16_t dispstatCfg_[2] = {0, 0};
    void onLineStart();

    // ---- interrupt controller
    struct IrqCtl { uint32_t ime = 0, ie = 0, ifl = 0; } irq_[2];
    void updateIrq();

    // ---- timers
    struct Timer { uint16_t reload = 0; uint16_t ctrl = 0; uint32_t counter = 0; uint64_t start = 0; } timers_[2][4];
    uint64_t timerPeriod(const Timer& t) const;
    uint32_t timerCounter(int c, int t);
    void scheduleTimer(int c, int t);
    void timerOverflow(int c, int t, uint64_t at);
    void cascadeTick(int c, int t);
    void timerWriteCtrl(int c, int t, uint16_t v);

    // ---- DMA
    struct Dma { uint32_t sad = 0, dad = 0, cnt = 0, isad = 0, idad = 0, ilen = 0; } dma_[2][4];
    int dmaTiming(int c, uint32_t cnt) const;   // normalised: 0 imm, 1 vblank, 2 hblank, 3 display start, 5 cart, 9 other
    void dmaStart(int c, int ch);
    void runDma(int c, int ch, uint32_t maxUnits = 0xFFFFFFFFu);   // maxUnits: cart DMA moves only what the card has ready
    uint32_t cartWordsReady() const { return (romctrl_ & (1u << 23)) && cartPos_ < cartBuf_.size() ? (uint32_t)((cartBuf_.size() - cartPos_) / 4) : 0; }
    void triggerDma(int c, int timing);
    void pumpCartDma(int c, int ch);
    // VRAMCNT write history for the diagnostic report (games that remap banks at run time)
    struct VramLog { uint8_t cpu, bank, v; uint16_t vcount; uint64_t frame; };
    void logVramCnt(int cpu, int bank, uint8_t v);
    VramLog vramLog_[24] = {}; uint32_t vramLogHead_ = 0, vramCntTotal_ = 0, vramCntSeen_[9][256] = {};

    // ---- IPC
    struct Ipc { uint8_t out = 0; bool irqEn = false; uint16_t fifoCnt = 0; std::deque<uint32_t> send; uint32_t lastRecv = 0; } ipc_[2];
    uint32_t ipcFifoCntRead(int c);
    void ipcFifoCntWrite(int c, uint32_t v);
    void ipcSendWrite(int c, uint32_t v);
    uint32_t ipcRecvRead(int c);

    // ---- cartridge
    std::vector<uint8_t> rom_;
    RomHeader hdr_;
    uint32_t romctrl_ = 0, auxspicnt_ = 0;
    std::vector<uint8_t> cartBuf_;
    size_t cartPos_ = 0;
    void cartStart(int c);
    uint32_t cartRead();
    void cartFinish();

    Gpu2D gpu2d_{mem};
    Gpu3D gpu3d_{mem};
    Rtc rtc_;
    SpiBus spi_;
    BackupChip backup_;
    Spu spu_{mem.io7, bus7};

    // ---- diagnostics
    struct IoRec { uint32_t addr, value; uint8_t cpu, size, write; };
    uint64_t irqRaised_[2][32] = {};   // how often each interrupt source fired (spots interrupt storms)
    IoRec ioRing_[48] = {}; int ioRingPos_ = 0; uint64_t ioCount_ = 0; bool inDiag_ = false;
    std::unordered_map<uint32_t, uint32_t> pcHist_[2];
    uint32_t pcSamples_[2] = {0, 0}, haltSamples_[2] = {0, 0};
    std::unordered_map<std::string, int> warnCounts_;
    std::unordered_map<uint64_t, int> unmappedSeen_;
    struct RegProf { uint32_t visible = 0, blank = 0; int minLine = 999, maxLine = -1; } regProf_[2][28];   // 2D regs written during visible lines vs VBlank
    void recordIo(int cpu, uint32_t addr, uint32_t value, int size, bool write);
    // instruction-level micro-trace taken while building a report
    struct TraceEv { uint32_t addr, val; uint8_t cpu, kind, size; };   // kind: 0 instruction, 1 read, 2 write
    std::vector<TraceEv> trace_; bool tracing_ = false; uint32_t curPc_ = 0xFFFFFFFF; uint32_t rng_ = 0x2545F491;
    void traceStep(int c);
    uint32_t nextRand() { rng_ ^= rng_ << 13; rng_ ^= rng_ >> 17; rng_ ^= rng_ << 5; return rng_; }

    // ---- Wi-Fi: just enough of the register file that ARM7 initialisation can finish
    uint16_t wifi_[0x1000] = {}; uint8_t bb_[256] = {}; bool wifiSeen_ = false;
    uint32_t wifiRead(uint32_t off, int size);
    void wifiWrite(uint32_t off, uint32_t v, int size);

    uint32_t spiCnt_ = 0, spiData_ = 0;
    uint8_t auxData_ = 0;
    std::vector<uint8_t> pendingSave_;
    bool overrideSet_ = false;
    BackupChip::Kind overrideKind_ = BackupChip::Kind::None;
    size_t overrideSize_ = 0;
    std::vector<int16_t> audio_;       // interleaved stereo ring
    size_t audioHead_ = 0;
    void spiWrite(uint32_t v, uint32_t mask);
    uint32_t spuRead(uint32_t a);
    void spuWrite(uint32_t a, uint32_t v, uint32_t mask);

    // ---- misc registers
    uint16_t keys_ = 0; bool touching_ = false;
    void mathUpdate();

    // ---- raw register storage fallback
    std::vector<uint8_t>& raw(int c) { return c == 0 ? mem.io9 : mem.io7; }
    uint32_t rawRead(int c, uint32_t a);
    void rawWrite(int c, uint32_t a, uint32_t v, uint32_t mask);
    uint32_t readReg(int c, uint32_t a);
    void writeReg(int c, uint32_t a, uint32_t v, uint32_t mask);

    // ---- HLE BIOS (hle_bios.cpp)
    bool realBios_ = false;
    bool intrWaiting_[2] = {false, false};
    void installHleBios();
    bool hleSwi(int c, ArmCpu& cpu);
    void directBoot();
    void warn(const std::string& s);
    friend struct HleHelpers;
};

} // namespace dsemu
