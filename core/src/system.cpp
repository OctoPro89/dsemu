#include "system.h"
#include <set>
#include <algorithm>
#include <cstdio>
#include <cstring>

namespace dsemu {

namespace {
constexpr uint64_t kNever = ~0ull;
constexpr uint64_t kLineUnits = 355 * 6 * 2;     // 4260 ARM9 cycles per scanline
constexpr uint64_t kHBlankAt = 256 * 6 * 2;      // HBlank begins after 256 visible dots
constexpr int kLines = 263, kVisible = 192;
const uint32_t kDiv[4] = {1, 64, 256, 1024};
}

NdsSystem::NdsSystem() {
    rtc_.onGameSet = [this](const std::string& m) { if (log) log(m); };
    bus9.setIo(this);
    bus7.setIo(this);
    for (auto& e : evt_) e = kNever;
    evt_[EvHBlank] = kHBlankAt;
    evt_[EvLineEnd] = kLineUnits;
    evt_[EvSound] = 2048;   // one audio sample per 1024 ARM7 cycles
    evt_[EvProf] = DSEMU_DIAG ? 5000 : kNever;   // PC sampler only when diagnostics are compiled in
    gpu2d_.set3dSource(gpu3d_.frame());
    ipc_[0].fifoCnt = ipc_[1].fifoCnt = 0;
    installHleBios();
}

// ===================================================================== raw registers
uint32_t NdsSystem::rawRead(int c, uint32_t a) { uint32_t v; std::memcpy(&v, &raw(c)[a], 4); return v; }
void NdsSystem::rawWrite(int c, uint32_t a, uint32_t v, uint32_t mask) {
    uint32_t cur = rawRead(c, a);
    cur = (cur & ~mask) | (v & mask);
    std::memcpy(&raw(c)[a], &cur, 4);
}

// ===================================================================== scheduler
void NdsSystem::runCycles(uint64_t units) {
    uint64_t end = now_ + units;
    stopAt_ = end;
    while (now_ < end) runSlice();
    stopAt_ = kNever;
}

void NdsSystem::runFrame() {
    frameDone_ = false;
    while (!frameDone_) runSlice();
}

void NdsSystem::runSlice() {
    uint64_t next = stopAt_;
    for (auto e : evt_) if (e < next) next = e;
    bool h9 = cpu9.halted && !(cpu9.irqLine || cpu9.wakeLine);
    bool h7 = cpu7.halted && !(cpu7.irqLine || cpu7.wakeLine);
    if (h9 && h7) {
        now_ = next;
    } else if (tracing_) {
        while (now_ < next) { traceStep(0); traceStep(0); traceStep(1); now_ += 2; }
    } else {
        while (now_ < next) {
            cpu9.step();
            cpu9.step();
            cpu7.step();
            now_ += 2;
        }
    }
    processEvents();
}

void NdsSystem::processEvents() {
    for (;;) {
        int idx = -1; uint64_t best = kNever;
        for (int i = 0; i < EvCount; i++) if (evt_[i] < best) { best = evt_[i]; idx = i; }
        if (idx < 0 || best > now_) return;
        if (idx == EvHBlank) {
            evt_[EvHBlank] = kNever;
            hblankFlag_ = true;
            if (vcount_ < kVisible) gpu2d_.renderLine(vcount_);   // scanline is complete: render with current registers
            for (int c = 0; c < 2; c++) if (dispstatCfg_[c] & 0x10) raiseIrq(c, IrqHBlank);
            if (vcount_ < kVisible) { triggerDma(0, 2); triggerDma(1, 2); }
        } else if (idx == EvLineEnd) {
            lineStart_ += kLineUnits;
            evt_[EvHBlank] = lineStart_ + kHBlankAt;
            evt_[EvLineEnd] = lineStart_ + kLineUnits;
            vcount_ = (vcount_ + 1) % kLines;
            onLineStart();
        } else if (idx == EvSound) {
            evt_[EvSound] = best + 2048;
            int16_t l, r;
            spu_.tick(l, r);
            {   // geometry FIFO pops: 'less than half full' fires on every pop, 'empty' when the last word is taken
                bool popped, nowEmpty;
                gpu3d_.drainFifo(32, popped, nowEmpty);
                if ((gpu3d_.irqMode() == 1 && popped) || (gpu3d_.irqMode() == 2 && nowEmpty)) raiseIrq(0, 21);
            }
            audio_.push_back(l); audio_.push_back(r);
            const size_t cap = 2 * 32768;   // keep at most ~1 second if nobody is draining
            if (audio_.size() - audioHead_ > cap) audioHead_ = audio_.size() - cap;
        } else if (idx == EvDmaIrq) {
            evt_[EvDmaIrq] = kNever;
            for (int cc = 0; cc < 2; cc++) for (int ch = 0; ch < 4; ch++)
                if (dmaIrqPend_[cc] & (1u << ch)) raiseIrq(cc, IrqDma0 + ch);
            dmaIrqPend_[0] = dmaIrqPend_[1] = 0;
        } else if (idx == EvProf) {
            evt_[EvProf] = DSEMU_DIAG ? best + 1500 + (nextRand() & 2047) : kNever;   // jittered, so it can't phase-lock onto a short loop
            for (int c = 0; c < 2; c++) {
                ArmCpu& cpu = c == 0 ? cpu9 : cpu7;
                pcSamples_[c]++;
                if (cpu.halted) haltSamples_[c]++;
                else { auto& h = pcHist_[c]; uint32_t pc = cpu.pc(); auto it = h.find(pc); if (it != h.end()) it->second++; else if (h.size() < 4096) h[pc] = 1; }
            }
        } else {
            int k = idx - EvTimer;
            evt_[idx] = kNever;
            timerOverflow(k / 4, k % 4, best);
        }
    }
}

void NdsSystem::onLineStart() {
    hblankFlag_ = false;
    if (vcount_ == 0) gpu2d_.startFrame();
    if (vcount_ == kVisible) {
        gpu3d_.vblank();   // render the scene queued by SWAP_BUFFERS; it is displayed from the next frame on
        vblankFlag_ = true;
        for (int c = 0; c < 2; c++) if (dispstatCfg_[c] & 0x08) raiseIrq(c, IrqVBlank);
        triggerDma(0, 1); triggerDma(1, 1);
    }
    if (vcount_ == kLines - 1) vblankFlag_ = false;
    for (int c = 0; c < 2; c++) {
        uint32_t cmp = ((dispstatCfg_[c] >> 8) & 0xFF) | ((dispstatCfg_[c] & 0x80) << 1);
        vmatchFlag_[c] = (uint32_t)vcount_ == cmp;
        if (vmatchFlag_[c] && (dispstatCfg_[c] & 0x20)) raiseIrq(c, IrqVCount);
    }
    if (vcount_ < kVisible) triggerDma(0, 3);
    if (vcount_ == 0) frameDone_ = true;
}

// ===================================================================== interrupts
void NdsSystem::raiseIrq(int c, int bit) { if (DSEMU_DIAG) irqRaised_[c][bit & 31]++; irq_[c].ifl |= 1u << bit; updateIrq(); }

void NdsSystem::updateIrq() {
    for (int c = 0; c < 2; c++) {
        ArmCpu& cpu = c == 0 ? cpu9 : cpu7;
        bool pend = (irq_[c].ie & irq_[c].ifl) != 0;
        cpu.wakeLine = pend;
        cpu.irqLine = pend && (irq_[c].ime & 1);
    }
}

// ===================================================================== timers
uint64_t NdsSystem::timerPeriod(const Timer& t) const { return (uint64_t)kDiv[t.ctrl & 3] * 2; }

uint32_t NdsSystem::timerCounter(int c, int t) {
    Timer& T = timers_[c][t];
    if (!(T.ctrl & 0x80) || ((T.ctrl & 4) && t > 0)) return T.counter;
    return (uint32_t)((T.counter + (now_ - T.start) / timerPeriod(T)) & 0xFFFF);
}

void NdsSystem::scheduleTimer(int c, int t) {
    Timer& T = timers_[c][t];
    uint64_t& e = evt_[EvTimer + c * 4 + t];
    e = kNever;
    if (!(T.ctrl & 0x80) || ((T.ctrl & 4) && t > 0)) return;
    e = T.start + (uint64_t)(0x10000 - T.counter) * timerPeriod(T);
}

void NdsSystem::cascadeTick(int c, int t) {
    Timer& N = timers_[c][t];
    if ((N.ctrl & 0x84) != 0x84) return;
    if (++N.counter > 0xFFFF) {
        N.counter = N.reload;
        if (N.ctrl & 0x40) raiseIrq(c, IrqTimer0 + t);
        if (t < 3) cascadeTick(c, t + 1);
    }
}

void NdsSystem::timerOverflow(int c, int t, uint64_t at) {
    Timer& T = timers_[c][t];
    T.counter = T.reload;
    T.start = at;
    if (T.ctrl & 0x40) raiseIrq(c, IrqTimer0 + t);
    if (t < 3) cascadeTick(c, t + 1);
    scheduleTimer(c, t);
}

void NdsSystem::timerWriteCtrl(int c, int t, uint16_t v) {
    Timer& T = timers_[c][t];
    bool wasOn = T.ctrl & 0x80, nowOn = v & 0x80;
    if (wasOn) T.counter = timerCounter(c, t);  // snapshot under the old settings
    T.ctrl = v & 0xC7;
    if (!wasOn && nowOn) { T.counter = T.reload; T.start = now_; }
    else if (wasOn) T.start = now_;
    scheduleTimer(c, t);
}

// ===================================================================== DMA
int NdsSystem::dmaTiming(int c, uint32_t cnt) const {
    if (c == 0) return (cnt >> 27) & 7;
    switch ((cnt >> 28) & 3) { case 0: return 0; case 1: return 1; case 2: return 5; default: return 9; }
}

void NdsSystem::dmaStart(int c, int ch) {
    Dma& D = dma_[c][ch];
    uint32_t addrMask = (c == 0 || ch == 3) ? 0x0FFFFFFF : 0x07FFFFFF;
    uint32_t lenMask = c == 0 ? 0x1FFFFF : (ch == 3 ? 0xFFFF : 0x3FFF);
    D.isad = D.sad & addrMask;
    D.idad = D.dad & addrMask;
    D.ilen = D.cnt & lenMask;
    if (D.ilen == 0) D.ilen = lenMask + 1;
    int tm = dmaTiming(c, D.cnt);
    if (tm == 0 || (c == 0 && tm == 7)) runDma(c, ch);   // geometry-FIFO DMA: the FIFO never fills, so it completes at once
    else if (tm == 5) pumpCartDma(c, ch);   // card data already waiting
}

void NdsSystem::runDma(int c, int ch, uint32_t maxUnits) {
    Dma& D = dma_[c][ch];
    IBus& bus = c == 0 ? static_cast<IBus&>(bus9) : static_cast<IBus&>(bus7);
    bool w32 = D.cnt & (1u << 26);
    int dctl = (D.cnt >> 21) & 3, sctl = (D.cnt >> 23) & 3;
    int32_t step = w32 ? 4 : 2;
    D.isad &= ~(uint32_t)(step - 1);
    D.idad &= ~(uint32_t)(step - 1);
    uint32_t units = D.ilen < maxUnits ? D.ilen : maxUnits;
    for (uint32_t i = 0; i < units; i++) {
        if (w32) bus.write32(D.idad, bus.read32(D.isad));
        else bus.write16(D.idad, bus.read16(D.isad));
        D.isad += sctl == 1 ? -step : sctl == 2 ? 0 : step;
        D.idad += dctl == 1 ? -step : dctl == 2 ? 0 : step;
    }
    D.ilen -= units;
    if (D.ilen != 0) return;   // partial (card) transfer: stays armed and continues when the next block is ready
    bool repeat = (D.cnt >> 25) & 1;
    if (repeat && dmaTiming(c, D.cnt) != 0) {
        uint32_t lenMask = c == 0 ? 0x1FFFFF : (ch == 3 ? 0xFFFF : 0x3FFF);
        D.ilen = D.cnt & lenMask;
        if (D.ilen == 0) D.ilen = lenMask + 1;
        if (dctl == 3) D.idad = D.dad & ((c == 0 || ch == 3) ? 0x0FFFFFFF : 0x07FFFFFF);
    } else {
        D.cnt &= ~(1u << 31);
    }
    if (D.cnt & (1u << 30)) {
        // A transfer takes time on real hardware: code that starts a DMA and then sets a 'busy' flag must run before the
        // completion handler does. Raising the IRQ inside the very store that started the DMA let the handler clear the
        // flag first, after which the game set it and waited forever (Pokemon Platinum, geometry-FIFO DMA).
        dmaIrqPend_[c] |= (uint8_t)(1u << ch);
        uint64_t at = now_ + 48 + 6ull * units;
        if (at < evt_[EvDmaIrq]) evt_[EvDmaIrq] = at;
    }
}

void NdsSystem::logVramCnt(int cpu, int bank, uint8_t v) {
#if !DSEMU_DIAG
    (void)cpu; (void)bank; (void)v; return;
#endif
    vramCntTotal_++;
    vramCntSeen_[bank][v] = vramCntSeen_[bank][v] < 0xFFFFFFFFu ? vramCntSeen_[bank][v] + 1 : vramCntSeen_[bank][v];
    VramLog& e = vramLog_[vramLogHead_++ % 24];
    e.cpu = (uint8_t)cpu; e.bank = (uint8_t)bank; e.v = v; e.vcount = (uint16_t)vcount_; e.frame = (uint64_t)(now_ / 1117132);   // emulated frames since power-on
}

// Card-paced DMA: the hardware re-triggers the channel for every word the card delivers. The SDK uses a repeating DMA
// of length 1 (cnt=AF000001: 32-bit, repeat, fixed source 04100010, timing 5), so a single runDma() call moves one word
// and then waits for the next trigger. The whole card buffer is available at once here, so keep triggering until the
// channel is disabled or the card has no more words. (Without this Pokemon Diamond/Platinum stall after the title
// screen: only the first word of each card block ever arrived.)
void NdsSystem::pumpCartDma(int c, int ch) {
    for (uint32_t guard = 0; guard < 0x40000; guard++) {
        Dma& D = dma_[c][ch];
        if (!(D.cnt >> 31) || dmaTiming(c, D.cnt) != 5) return;
        uint32_t n = cartWordsReady();
        if (!n) return;
        runDma(c, ch, n);
    }
}

void NdsSystem::triggerDma(int c, int timing) {
    for (int ch = 0; ch < 4; ch++) {
        Dma& D = dma_[c][ch];
        if (!((D.cnt >> 31) && dmaTiming(c, D.cnt) == timing)) continue;
        if (timing == 5) pumpCartDma(c, ch);   // card DMA is paced by the card, a word at a time
        else runDma(c, ch);
    }
}

// ===================================================================== IPC
uint32_t NdsSystem::ipcFifoCntRead(int c) {
    Ipc& me = ipc_[c]; Ipc& other = ipc_[1 - c];
    uint32_t v = me.fifoCnt & (0x0004 | 0x0400 | 0x4000 | 0x8000);
    if (me.send.empty()) v |= 0x0001;
    if (me.send.size() >= 16) v |= 0x0002;
    if (other.send.empty()) v |= 0x0100;
    if (other.send.size() >= 16) v |= 0x0200;
    return v;
}

void NdsSystem::ipcFifoCntWrite(int c, uint32_t v) {
    Ipc& me = ipc_[c]; Ipc& other = ipc_[1 - c];
    uint16_t old = me.fifoCnt;
    if (v & 0x4000) me.fifoCnt &= ~0x4000;
    const uint16_t wr = 0x0004 | 0x0400 | 0x8000;
    me.fifoCnt = (me.fifoCnt & ~wr) | (v & wr);
    if (v & 0x0008) {
        bool had = !me.send.empty();
        me.send.clear();
        if (had && (me.fifoCnt & 0x0004)) raiseIrq(c, IrqIpcSendEmpty);
    }
    if (!(old & 0x0004) && (me.fifoCnt & 0x0004) && me.send.empty()) raiseIrq(c, IrqIpcSendEmpty);
    if (!(old & 0x0400) && (me.fifoCnt & 0x0400) && !other.send.empty()) raiseIrq(c, IrqIpcRecvNotEmpty);
}

void NdsSystem::ipcSendWrite(int c, uint32_t v) {
    Ipc& me = ipc_[c]; Ipc& other = ipc_[1 - c];
    if (!(me.fifoCnt & 0x8000)) return;
    if (me.send.size() >= 16) { me.fifoCnt |= 0x4000; return; }
    bool wasEmpty = me.send.empty();
    me.send.push_back(v);
    if (wasEmpty && (other.fifoCnt & 0x0400)) raiseIrq(1 - c, IrqIpcRecvNotEmpty);
}

uint32_t NdsSystem::ipcRecvRead(int c) {
    Ipc& me = ipc_[c]; Ipc& snd = ipc_[1 - c];
    if (snd.send.empty()) { me.fifoCnt |= 0x4000; return me.lastRecv; }
    uint32_t v = snd.send.front();
    if (!(me.fifoCnt & 0x8000)) return v;
    snd.send.pop_front();
    me.lastRecv = v;
    if (snd.send.empty() && (snd.fifoCnt & 0x0004)) raiseIrq(1 - c, IrqIpcSendEmpty);
    return v;
}

// ===================================================================== cartridge
void NdsSystem::cartStart(int c) {
    const uint8_t* cmd = &raw(c)[0x1A8];
    uint32_t n = (romctrl_ >> 24) & 7;
    size_t size = n == 0 ? 0 : n == 7 ? 4 : (size_t)(0x100u << n);
    cartBuf_.assign(size, 0xFF);
    cartPos_ = 0;
    switch (cmd[0]) {
    case 0xB7: {
        uint32_t addr = ((uint32_t)cmd[1] << 24) | (cmd[2] << 16) | (cmd[3] << 8) | cmd[4];
        if (addr < 0x8000) addr = 0x8000 + (addr & 0x1FF);
        uint32_t base = addr & ~0xFFFu;
        for (size_t i = 0; i < size; i++) {
            uint32_t o = base + ((addr + (uint32_t)i) & 0xFFF);
            cartBuf_[i] = o < rom_.size() ? rom_[o] : 0xFF;
        }
        break;
    }
    case 0x00:
        for (size_t i = 0; i < size; i++) cartBuf_[i] = (i & 0xFFF) < rom_.size() ? rom_[i & 0xFFF] : 0xFF;
        break;
    case 0x90: case 0xB8: {
        const uint8_t id[4] = {0xC2, 0x1F, 0x00, 0x00};
        for (size_t i = 0; i < size; i++) cartBuf_[i] = id[i & 3];
        break;
    }
    case 0x9F: break;  // dummy: all 0xFF
    default: {
        char b[80]; std::snprintf(b, sizeof b, "cartridge command 0x%02X is not implemented", cmd[0]); warn(b);
        std::fill(cartBuf_.begin(), cartBuf_.end(), 0); break;
    }
    }
    if (size == 0) { cartFinish(); return; }
    romctrl_ |= (1u << 23) | (1u << 31);
    int owner = (mem.io9[0x205] >> 3) & 1 ? 1 : 0;
    triggerDma(owner, 5);
}

uint32_t NdsSystem::cartRead() {
    if (cartPos_ >= cartBuf_.size()) return 0xFFFFFFFFu;
    uint32_t v = 0;
    for (int i = 0; i < 4 && cartPos_ + i < cartBuf_.size(); i++) v |= (uint32_t)cartBuf_[cartPos_ + i] << (8 * i);
    cartPos_ += 4;
    if (cartPos_ >= cartBuf_.size()) cartFinish();
    return v;
}

void NdsSystem::cartFinish() {
    romctrl_ &= ~((1u << 23) | (1u << 31));
    int owner = (mem.io9[0x205] >> 3) & 1 ? 1 : 0;
    if (auxspicnt_ & 0x4000) raiseIrq(owner, IrqCartDone);
}

// ===================================================================== math (ARM9 divider / square root)
void NdsSystem::mathUpdate() {
    auto& io = mem.io9;
    auto r64 = [&](uint32_t a) { uint64_t v; std::memcpy(&v, &io[a], 8); return v; };
    auto w64 = [&](uint32_t a, uint64_t v) { std::memcpy(&io[a], &v, 8); };
    uint16_t dc; std::memcpy(&dc, &io[0x280], 2);
    int mode = dc & 3;
    int64_t num, den;
    if (mode == 0) { num = (int32_t)r64(0x290); den = (int32_t)r64(0x298); }
    else if (mode == 1) { num = (int64_t)r64(0x290); den = (int32_t)r64(0x298); }
    else { num = (int64_t)r64(0x290); den = (int64_t)r64(0x298); }
    int64_t q, rem;
    dc &= ~0x4000;
    if (den == 0) { dc |= 0x4000; q = num < 0 ? 1 : -1; rem = num; }
    else if (num == INT64_MIN && den == -1) { q = INT64_MIN; rem = 0; }
    else { q = num / den; rem = num % den; }
    std::memcpy(&io[0x280], &dc, 2);
    w64(0x2A0, (uint64_t)q);
    w64(0x2A8, (uint64_t)rem);

    uint16_t sc; std::memcpy(&sc, &io[0x2B0], 2);
    uint64_t param = (sc & 1) ? r64(0x2B8) : (uint32_t)r64(0x2B8);
    uint64_t res = 0, bit = 1ull << 62, x = param;
    while (bit > x) bit >>= 2;
    while (bit) { if (x >= res + bit) { x -= res + bit; res = (res >> 1) + bit; } else res >>= 1; bit >>= 2; }
    uint32_t r32 = (uint32_t)res;
    std::memcpy(&io[0x2B4], &r32, 4);
}

// ===================================================================== diagnostics
void NdsSystem::traceStep(int c) {
    ArmCpu& cpu = c == 0 ? cpu9 : cpu7;
    if (!cpu.halted) {
        IBus& bus = c == 0 ? static_cast<IBus&>(bus9) : static_cast<IBus&>(bus7);
        curPc_ = cpu.pc();
        bool th = cpu.thumb();
        uint32_t op = th ? bus.read16(curPc_ & ~1u) : bus.read32(curPc_ & ~3u);
        if (trace_.size() > 6000) trace_.erase(trace_.begin(), trace_.begin() + 3000);
        trace_.push_back({curPc_, op, (uint8_t)c, 0, (uint8_t)(th ? 2 : 4)});
    }
    cpu.step();
    curPc_ = 0xFFFFFFFF;
}

void NdsSystem::traceMem(int cpu, uint32_t addr, uint32_t value, int size, bool write) {
    if (!tracing_ || addr == curPc_) return;   // skip the instruction fetch itself
    trace_.push_back({addr, value, (uint8_t)(cpu == 9 ? 0 : 1), (uint8_t)(write ? 2 : 1), (uint8_t)size});
}

void NdsSystem::warn(const std::string& msg) {
    int& n = warnCounts_[msg];
    n++;
    if (!log) return;
    if (n == 1) log(msg);
    else if ((n & (n - 1)) == 0) log(msg + " (seen " + std::to_string(n) + " times)");   // 2, 4, 8, ...
}

void NdsSystem::onUndefined(int cpu, uint32_t pc, uint32_t opcode, bool thumb) {
    char b[120];
    std::snprintf(b, sizeof b, "ARM%d: undefined %s instruction 0x%0*X at 0x%08X", cpu, thumb ? "Thumb" : "ARM", thumb ? 4 : 8, opcode, pc);
    warn(b);
}

void NdsSystem::unmapped(int cpu, uint32_t addr, bool write) {
    if (inDiag_) return;
    uint64_t key = ((uint64_t)cpu << 40) | ((uint64_t)(write ? 1 : 0) << 36) | (addr >> 12);
    if (unmappedSeen_.size() > 80) return;
    if (unmappedSeen_[key]++ == 0) {
        char b[120];
        std::snprintf(b, sizeof b, "ARM%d: %s of unmapped memory at 0x%08X", cpu, write ? "write" : "read", addr);
        warn(b);
    }
}

std::string NdsSystem::diagnose() {
    struct Guard { bool& f; explicit Guard(bool& x) : f(x) { f = true; } ~Guard() { f = false; } } guard(inDiag_);   // our own reads must not show up below
    std::string out;
    char b[256];
    auto line = [&](const char* fmt, auto... a) {
        if constexpr (sizeof...(a) == 0) out += fmt;
        else { std::snprintf(b, sizeof b, fmt, a...); out += b; }
        out += "\n";
    };
    line("=== dsemu diagnostic report ===");
    line("emulated time: %.2f s   frame lines: vcount=%d", (double)now_ / 67027964.0, vcount_);
    line("ROM: '%s' (%s)   BIOS: %s   backup: %s", hdr_.title.c_str(), hdr_.gameCode.c_str(), realBios_ ? "real" : "HLE", backup_.describe().c_str());
    out += "backup commands seen: " + backup_.commandStats() + "\n";
    for (int c = 0; c < 2; c++) {
        ArmCpu& cpu = c == 0 ? cpu9 : cpu7;
        IBus& bus = c == 0 ? static_cast<IBus&>(bus9) : static_cast<IBus&>(bus7);
        line("");
        line("--- ARM%d ---", c == 0 ? 9 : 7);
        line("pc=%08X cpsr=%08X (%s, mode %02X)%s   IME=%u IE=%08X IF=%08X", cpu.pc(), cpu.cpsrValue(), cpu.thumb() ? "Thumb" : "ARM", cpu.cpsrValue() & 0x1F,
             cpu.halted ? " HALTED" : "", irq_[c].ime, irq_[c].ie, irq_[c].ifl);
        line("r0-r3  : %08X %08X %08X %08X", cpu.r[0], cpu.r[1], cpu.r[2], cpu.r[3]);
        line("r4-r7  : %08X %08X %08X %08X", cpu.r[4], cpu.r[5], cpu.r[6], cpu.r[7]);
        line("r8-r11 : %08X %08X %08X %08X", cpu.r[8], cpu.r[9], cpu.r[10], cpu.r[11]);
        line("r12 sp lr: %08X %08X %08X", cpu.r[12], cpu.r[13], cpu.r[14]);
        uint32_t samples = pcSamples_[c] ? pcSamples_[c] : 1;
        line("time halted: %.0f%%   (profiled %u samples)", 100.0 * haltSamples_[c] / samples, pcSamples_[c]);
        // top program counters
        std::vector<std::pair<uint32_t, uint32_t>> top(pcHist_[c].begin(), pcHist_[c].end());
        std::sort(top.begin(), top.end(), [](auto& x, auto& y) { return x.second > y.second; });
        line("hottest addresses (share of non-halted samples):");
        uint32_t running = 0; for (auto& kv : pcHist_[c]) running += kv.second;
        for (size_t i = 0; i < top.size() && i < 8; i++) {
            bool th = cpu.thumb();
            line("  %08X  %5.1f%%   %s", top[i].first, running ? 100.0 * top[i].second / running : 0.0,
                 [&]() { static char t[40]; if (th) std::snprintf(t, sizeof t, "opcode %04X", bus.read16(top[i].first & ~1u)); else std::snprintf(t, sizeof t, "opcode %08X", bus.read32(top[i].first & ~3u)); return t; }());
        }
        if (!top.empty()) {   // code around the hottest address
            uint32_t base = top[0].first & ~3u;
            line("code near hottest address:");
            for (int k = -2; k <= 5; k++) line("  %08X: %08X", base + 4 * k, bus.read32(base + 4 * k));
        }
    }
    line("");
    line("--- display / video ---");
    line("DISPCNT A=%08X B=%08X   POWCNT1=%04X   DISP3DCNT=%08X", bus9.read32(0x04000000), bus9.read32(0x04001000), bus9.read16(0x04000304), bus9.read32(0x04000060));
    line("VRAMCNT A-D: %02X %02X %02X %02X   E-G: %02X %02X %02X   H,I: %02X %02X   WRAMCNT=%u",
         mem.vram.cnt(0), mem.vram.cnt(1), mem.vram.cnt(2), mem.vram.cnt(3), mem.vram.cnt(4), mem.vram.cnt(5), mem.vram.cnt(6), mem.vram.cnt(7), mem.vram.cnt(8), mem.wramcnt);
    {
        line("VRAMCNT writes: %u total.  Values written per bank (value x count):", vramCntTotal_);
        for (int b = 0; b < 9; b++) {
            std::string t; char tmp[32];
            for (int v = 0; v < 256; v++) if (vramCntSeen_[b][v]) { std::snprintf(tmp, sizeof tmp, " %02X x%u", v, vramCntSeen_[b][v]); t += tmp; }
            if (!t.empty()) line("  bank %c:%s", "ABCDEFGHI"[b], t.c_str());
        }
        uint32_t n = std::min<uint32_t>(vramLogHead_, 24);
        line("  last %u writes (oldest first): bank=value @frame/scanline", n);
        for (uint32_t i = vramLogHead_ - n; i < vramLogHead_; i++) {
            const VramLog& e = vramLog_[i % 24];
            line("    %c=%02X @%llu/%u", "ABCDEFGHI"[e.bank], e.v, (unsigned long long)e.frame, e.vcount);
        }
    }
    line("DISPCAPCNT(display capture)=%08X   MASTER_BRIGHT A=%04X B=%04X", bus9.read32(0x04000064), bus9.read16(0x0400006C), bus9.read16(0x0400106C));
    for (int e = 0; e < 2; e++) {   // what each engine actually put on screen: distinct colours per 16-line band
        const uint32_t* fb = gpu2d_.framebuffer(e);
        std::string bands;
        for (int band = 0; band < 12; band++) {
            std::set<uint32_t> cols;
            for (int i = band * 16 * 256; i < (band + 1) * 16 * 256; i++) cols.insert(fb[i]);
            bands += " " + std::to_string(cols.size());
        }
        line("framebuffer engine %c (%s screen): distinct colours per 16-line band:%s", e ? 'B' : 'A', (topEngine() == e) ? "top" : "bottom", bands.c_str());
    }
    for (int e = 0; e < 2; e++) {   // 2D engine registers, so a wrong-looking screen can be traced to its source
        uint32_t base = 0x04000000u + e * 0x1000;
        line("2D engine %c: DISPCNT=%08X BGCNT %04X %04X %04X %04X  BGHOFS/VOFS %04X/%04X %04X/%04X %04X/%04X %04X/%04X", e ? 'B' : 'A',
             bus9.read32(base), bus9.read16(base + 8), bus9.read16(base + 10), bus9.read16(base + 12), bus9.read16(base + 14),
             bus9.read16(base + 0x10), bus9.read16(base + 0x12), bus9.read16(base + 0x14), bus9.read16(base + 0x16),
             bus9.read16(base + 0x18), bus9.read16(base + 0x1A), bus9.read16(base + 0x1C), bus9.read16(base + 0x1E));
        line("             WIN0H=%04X WIN1H=%04X WIN0V=%04X WIN1V=%04X WININ=%04X WINOUT=%04X  BLDCNT=%04X BLDALPHA=%04X BLDY=%04X MOSAIC=%04X",
             bus9.read16(base + 0x40), bus9.read16(base + 0x42), bus9.read16(base + 0x44), bus9.read16(base + 0x46),
             bus9.read16(base + 0x48), bus9.read16(base + 0x4A), bus9.read16(base + 0x50), bus9.read16(base + 0x52), bus9.read16(base + 0x54), bus9.read16(base + 0x4C));
        {   // where each enabled BG's tiles and map live, and whether that VRAM is actually mapped (text-BG interpretation)
            const Vram::Region R = e ? Vram::BgB : Vram::BgA;
            uint32_t dc = bus9.read32(base);
            line("             BG VRAM 16KB pages mapped (bit i = page i): %08X   OBJ: %08X", mem.vram.pageMask(R), mem.vram.pageMask(e ? Vram::ObjB : Vram::ObjA));
            for (int bg = 0; bg < 4; bg++) {
                if (!(dc & (0x100u << bg))) continue;
                uint16_t cnt = bus9.read16(base + 8 + 2 * bg);
                uint32_t cb = ((cnt >> 2) & 0xF) * 0x4000, sb = ((cnt >> 8) & 0x1F) * 0x800;
                if (e == 0) { cb += ((dc >> 24) & 7) * 0x10000; sb += ((dc >> 27) & 7) * 0x10000; }
                line("             BG%d: tiles @%05X %s, map @%05X %s, prio %d, %s", bg, cb, mem.vram.mapped(R, cb) ? "mapped" : "UNMAPPED", sb,
                     mem.vram.mapped(R, sb) ? "mapped" : "UNMAPPED", cnt & 3, (cnt & 0x80) ? "256 colours" : "16 colours");
            }
        }
    }
    for (int e = 0; e < 2; e++) for (int i = 0; i < 28; i++) {
        const RegProf& p = regProf_[e][i];
        if (p.visible) line("2D engine %c reg +0x%02X written %u times on visible lines %d..%d (and %u times in VBlank) -- mid-frame changes", e ? 'B' : 'A', i * 4, p.visible, p.minLine, p.maxLine, p.blank);
    }
    for (int c = 0; c < 2; c++) for (int ch = 0; ch < 4; ch++) {
        const Dma& D = dma_[c][ch];
        if (D.cnt >> 31) line("DMA ARM%d ch%d ACTIVE: src=%08X dst=%08X cnt=%08X (timing %d)", c ? 7 : 9, ch, D.sad, D.dad, D.cnt, dmaTiming(c, D.cnt));
    }
    out += gpu3d_.report();
    for (int c = 0; c < 2; c++) {
        std::string o = c == 0 ? "interrupts raised ARM9:" : "interrupts raised ARM7:";
        for (int i = 0; i < 32; i++) if (irqRaised_[c][i]) { std::snprintf(b, sizeof b, " bit%d=%llu", i, (unsigned long long)irqRaised_[c][i]); o += b; }
        line("%s", o.c_str());
        o = c == 0 ? "timers ARM9 (reload/ctrl/counter):" : "timers ARM7 (reload/ctrl/counter):";
        for (int t = 0; t < 4; t++) { std::snprintf(b, sizeof b, "  T%d %04X/%04X/%04X", t, timers_[c][t].reload, timers_[c][t].ctrl, timerCounter(c, t) & 0xFFFF); o += b; }
        line("%s", o.c_str());
    }
    line("sound master=%04X   IPCSYNC9=%04X IPCSYNC7=%04X", bus7.read16(0x04000500), bus9.read16(0x04000180), bus7.read16(0x04000180));
    line("");
    line("--- last %d hardware-register accesses (oldest first, %llu total) ---", 48, (unsigned long long)ioCount_);
    for (int i = 0; i < 48; i++) {
        const IoRec& r = ioRing_[(ioRingPos_ + i) % 48];
        if (!r.size) continue;
        line("  ARM%d %s%d  %08X %s %0*X", r.cpu, r.write ? "W" : "R", r.size * 8, r.addr, r.write ? "<-" : "->", r.size * 2, r.value);
    }
    line("");
    line("--- warnings (each message once; count = times seen) ---");
    for (auto& kv : warnCounts_) line("  [%d] %s", kv.second, kv.first.c_str());
    if (warnCounts_.empty()) line("  (none)");

    // Micro-trace: run a few thousand cycles with instruction + memory tracing on and show the tail of each CPU's stream.
    // (This advances emulation very slightly; it exists so a stuck loop and the memory it polls are visible.)
    trace_.clear();
    tracing_ = true; bus9.setTrace(true); bus7.setTrace(true);
    runCycles(8000);
    tracing_ = false; bus9.setTrace(false); bus7.setTrace(false);
    for (int c = 0; c < 2; c++) {
        line("");
        line("--- ARM%d micro-trace: the last instructions executed (R/W = memory access, addr, value) ---", c == 0 ? 9 : 7);
        std::vector<TraceEv> mine;
        for (auto& e : trace_) if (e.cpu == c) mine.push_back(e);
        size_t from = mine.size() > 140 ? mine.size() - 140 : 0;
        if (mine.empty()) line("  (CPU did not execute: halted)");
        for (size_t i = from; i < mine.size(); i++) {
            const TraceEv& e = mine[i];
            if (e.kind == 0) line("  %08X  %0*X", e.addr, e.size * 2, e.val);
            else line("      %s%d %08X %s %0*X", e.kind == 2 ? "W" : "R", e.size * 8, e.addr, e.kind == 2 ? "<-" : "->", e.size * 2, e.val);
        }
    }
    for (auto& e : regProf_) for (auto& p : e) p = RegProf();
    pcHist_[0].clear(); pcHist_[1].clear(); pcSamples_[0] = pcSamples_[1] = haltSamples_[0] = haltSamples_[1] = 0;   // next report = fresh window
    return out;
}

// ===================================================================== Wi-Fi (minimal)
uint32_t NdsSystem::wifiRead(uint32_t o, int size) {
    if (!wifiSeen_) { wifiSeen_ = true; warn("ARM7 accessed the Wi-Fi registers (0x048xxxxx); only a minimal model exists"); }
    auto rd = [&](uint32_t a) -> uint32_t { return a == 0 ? 0xC340u : a == 0x15E ? 0u : wifi_[(a & 0x1FFE) >> 1]; };
    if (size == 4) return rd(o) | (rd(o + 2) << 16);
    uint32_t v = rd(o & ~1u);
    if (size == 1) return (v >> ((o & 1) * 8)) & 0xFF;
    return v;
}

void NdsSystem::wifiWrite(uint32_t o, uint32_t v, int size) {
    if (!wifiSeen_) { wifiSeen_ = true; warn("ARM7 accessed the Wi-Fi registers (0x048xxxxx); only a minimal model exists"); }
    auto wr = [&](uint32_t a, uint16_t val) {
        a &= 0x1FFE;
        if (a == 0) return;                      // chip ID is read-only
        wifi_[a >> 1] = val;
        if (a == 0x158) {                        // baseband chip access: command in the high nibble, register in the low byte
            int dir = (val >> 12) & 0xF, idx = val & 0xFF;
            if (dir == 6) wifi_[0x15C >> 1] = bb_[idx];
            else if (dir == 5) bb_[idx] = (uint8_t)wifi_[0x15A >> 1];
        }
    };
    if (bb_[0] != 0x6D) bb_[0] = 0x6D;           // baseband chip ID
    if (size == 4) { wr(o, (uint16_t)v); wr(o + 2, (uint16_t)(v >> 16)); }
    else if (size == 2) wr(o, (uint16_t)v);
    else { uint16_t cur = wifi_[(o & 0x1FFE) >> 1]; int sh = (o & 1) * 8; wr(o, (uint16_t)((cur & ~(0xFF << sh)) | ((v & 0xFF) << sh))); }
}

// ===================================================================== audio / SPI / sound registers
size_t NdsSystem::readAudio(int16_t* out, size_t frames) {
    size_t avail = (audio_.size() - audioHead_) / 2;
    size_t n = std::min(frames, avail);
    if (n == 0) return 0;
    std::memcpy(out, &audio_[audioHead_], n * 2 * sizeof(int16_t));
    audioHead_ += n * 2;
    if (audioHead_ > 65536 && audioHead_ * 2 > audio_.size()) {   // compact occasionally
        audio_.erase(audio_.begin(), audio_.begin() + (long)audioHead_);
        audioHead_ = 0;
    }
    return n;
}

void NdsSystem::spiWrite(uint32_t v, uint32_t mask) {
    if (mask & 0xFFFF) spiCnt_ = ((spiCnt_ & ~(mask & 0xFFFF)) | (v & mask & 0xFFFF)) & 0xCF03 & ~0x80u;
    if ((mask & 0xFFFF0000u) && (spiCnt_ & 0x8000)) {
        int dev = (spiCnt_ >> 8) & 3;
        bool hold = spiCnt_ & 0x800;
        if (spiCnt_ & 0x400) {   // 16-bit transfer
            uint8_t r1 = spi_.transfer(dev, (v >> 24) & 0xFF, true);
            uint8_t r2 = spi_.transfer(dev, (v >> 16) & 0xFF, hold);
            spiData_ = (uint32_t)((r1 << 8) | r2);
        } else {
            spiData_ = spi_.transfer(dev, (v >> 16) & 0xFF, hold);
        }
        if (spiCnt_ & 0x4000) raiseIrq(1, 23);
    }
}

uint32_t NdsSystem::spuRead(uint32_t a) {
    uint32_t v = rawRead(1, a);
    if (a < 0x500 && (a & 0xF) == 0) { if (spu_.busy((int)((a - 0x400) >> 4))) v |= 1u << 31; else v &= ~(1u << 31); }
    if (a == 0x508) v = (v & ~0x8080u) | spu_.capStatus();   // bit 7 / bit 15: capture 0 / 1 still running
    return v;
}

void NdsSystem::spuWrite(uint32_t a, uint32_t v, uint32_t mask) {
    rawWrite(1, a, v, mask);
    if (a < 0x500 && (a & 0xF) == 0) spu_.cntWritten((int)((a - 0x400) >> 4), 0, rawRead(1, a));
    if (a == 0x508) spu_.capCtrlWritten(mask);   // control bytes only: DAD/LEN writes must not restart a running capture
}

// ===================================================================== register dispatch
uint32_t NdsSystem::ioRead(int cpu, uint32_t addr, int size) {
    int c = cpu == 9 ? 0 : 1;
    uint32_t off = addr & 0x00FFFFFF, v = 0;
    if (off >= 0x800000 && off < 0x802000 && c == 1) v = wifiRead(off & 0x1FFF, size);
    else if (off >= 0x100000) {
        if (off == 0x100000) v = ipcRecvRead(c);
        else if (off == 0x100010) v = cartRead();
    } else if (off < 0x2000) {
        v = readReg(c, off & ~3u) >> ((off & 3) * 8);
        if (size == 1) v &= 0xFF; else if (size == 2) v &= 0xFFFF;
    }
    recordIo(cpu, addr, v, size, false);
    return v;
}

void NdsSystem::recordIo(int cpu, uint32_t addr, uint32_t value, int size, bool write) {
#if !DSEMU_DIAG
    (void)cpu; (void)addr; (void)value; (void)size; (void)write; return;
#endif
    if (inDiag_) return;
    IoRec& r = ioRing_[ioRingPos_]; ioRingPos_ = (ioRingPos_ + 1) % 48;
    r.addr = addr; r.value = value; r.cpu = (uint8_t)cpu; r.size = (uint8_t)size; r.write = write;
    ioCount_++;
}

void NdsSystem::ioWrite(int cpu, uint32_t addr, uint32_t value, int size) {
    int c = cpu == 9 ? 0 : 1;
    uint32_t off = addr & 0x00FFFFFF;
    recordIo(cpu, addr, value, size, true);
    if (DSEMU_DIAG && c == 0 && (off < 0x70 || (off >= 0x1000 && off < 0x1070))) {
        RegProf& p = regProf_[off >> 12][(off & 0xFFF) >> 2];
        if (vcount_ < kVisible) { p.visible++; p.minLine = std::min(p.minLine, vcount_); p.maxLine = std::max(p.maxLine, vcount_); }
        else p.blank++;
    }
    if (off >= 0x800000 && off < 0x802000 && c == 1) { wifiWrite(off & 0x1FFF, value, size); return; }
    if (off >= 0x2000) return;
    unsigned sh = (off & 3) * 8;
    uint32_t mask = size == 4 ? 0xFFFFFFFFu : (((1u << (size * 8)) - 1) << sh);
    writeReg(c, off & ~3u, value << sh, mask);
}

uint32_t NdsSystem::readReg(int c, uint32_t a) {
    if (c == 0 && a >= 0x600 && a < 0x6A4) return gpu3d_.readReg(a);
    if (c == 1 && a >= 0x400 && a < 0x520) return spuRead(a);
    if (a >= 0xB0 && a < 0xE0) {
        const Dma& D = dma_[c][(a - 0xB0) / 12];
        switch ((a - 0xB0) % 12) { case 0: return D.sad; case 4: return D.dad; default: return D.cnt; }
    }
    if (a >= 0x100 && a < 0x110) {
        int t = (a - 0x100) / 4;
        return timerCounter(c, t) | ((uint32_t)(timers_[c][t].ctrl & 0xC7) << 16);
    }
    switch (a) {
    case 0x004: {
        uint32_t f = (vblankFlag_ ? 1 : 0) | (hblankFlag_ ? 2 : 0) | (vmatchFlag_[c] ? 4 : 0);
        return (f | dispstatCfg_[c]) | ((uint32_t)vcount_ << 16);
    }
    case 0x130: return (uint32_t)(~keys_ & 0x3FF) | (rawRead(c, a) & 0xFFFF0000u);
    case 0x134:
        if (c == 1) {
            uint32_t ext = 0x7F;
            if (keys_ & (1 << 10)) ext &= ~1u;
            if (keys_ & (1 << 11)) ext &= ~2u;
            if (touching_) ext &= ~0x40u;
            return (rawRead(c, a) & 0xFFFF) | (ext << 16);
        }
        break;
    case 0x180: return (ipc_[1 - c].out & 0xF) | ((uint32_t)ipc_[c].out << 8) | (ipc_[c].irqEn ? 0x4000 : 0);
    case 0x184: return ipcFifoCntRead(c);
    case 0x1A0: return auxspicnt_ | ((uint32_t)auxData_ << 16);
    case 0x138: if (c == 1) { rtc_.setElapsed((double)now_ / 67027964.0); return rtc_.read() | (rawRead(c, a) & 0xFFFF0000u); } break;
    case 0x1C0: if (c == 1) return (spiCnt_ & 0xFFFF) | (spiData_ << 16); break;
    case 0x1A4: return romctrl_;
    case 0x208: return irq_[c].ime;
    case 0x210: return irq_[c].ie;
    case 0x214: return irq_[c].ifl;
    case 0x240: if (c == 1) return (rawRead(c, a) & ~0xFFFFu) | ((uint32_t)mem.wramcnt << 8) | mem.vram.arm7Status(); break;
    case 0x244: if (c == 0) return (rawRead(c, a) & 0x00FFFFFFu) | ((uint32_t)mem.wramcnt << 24); break;
    default: break;
    }
    return rawRead(c, a);
}

void NdsSystem::writeReg(int c, uint32_t a, uint32_t v, uint32_t mask) {
    if (c == 0 && a >= 0x400 && a < 0x600) { if (mask == 0xFFFFFFFFu) gpu3d_.writePort(a, v); return; }   // GXFIFO / geometry commands
    if (c == 0 && a == 0x600) {
        gpu3d_.writeStatus(v);
        if (gpu3d_.irqMode() == 1 || (gpu3d_.irqMode() == 2 && gpu3d_.fifoEmpty())) raiseIrq(0, 21);   // condition already true
        return;
    }
    if (c == 1 && a >= 0x400 && a < 0x520) { spuWrite(a, v, mask); return; }
    if (a >= 0xB0 && a < 0xE0) {
        int ch = (a - 0xB0) / 12;
        Dma& D = dma_[c][ch];
        switch ((a - 0xB0) % 12) {
            case 0: D.sad = (D.sad & ~mask) | (v & mask); break;
            case 4: D.dad = (D.dad & ~mask) | (v & mask); break;
            default: {
                uint32_t old = D.cnt;
                D.cnt = (D.cnt & ~mask) | (v & mask);
                if (!(old >> 31) && (D.cnt >> 31)) dmaStart(c, ch);
            }
        }
        return;
    }
    if (a >= 0x100 && a < 0x110) {
        int t = (a - 0x100) / 4;
        if (mask & 0xFFFF) timers_[c][t].reload = (uint16_t)((timers_[c][t].reload & ~mask) | (v & mask));
        if (mask & 0xFFFF0000u) {
            uint16_t cur = timers_[c][t].ctrl;
            timerWriteCtrl(c, t, (uint16_t)((cur & ~(mask >> 16)) | ((v & mask) >> 16)));
        }
        return;
    }
    switch (a) {
    case 0x004: {
        uint16_t m = (uint16_t)(mask & 0xFFB8);
        dispstatCfg_[c] = (uint16_t)((dispstatCfg_[c] & ~m) | (v & m));
        return;
    }
    case 0x180:
        if (mask & 0x0F00) ipc_[c].out = (v >> 8) & 0xF;
        if (mask & 0x4000) ipc_[c].irqEn = v & 0x4000;
        if ((mask & 0x2000) && (v & 0x2000) && ipc_[1 - c].irqEn) raiseIrq(1 - c, IrqIpcSync);
        return;
    case 0x184: if (mask & 0xFFFF) ipcFifoCntWrite(c, v & 0xFFFF); return;
    case 0x188: ipcSendWrite(c, v); return;
    case 0x1A0:
        if (mask & 0xFFFF) {   // same rules as DeSmuME's write_auxspicnt(): chip select dropping ends the transaction
            uint16_t old = (uint16_t)auxspicnt_;
            auxspicnt_ = (auxspicnt_ & ~(mask & 0xFFFF)) | (v & mask & 0xFFFF);
            bool csOld = old & 0x40, cs = auxspicnt_ & 0x40, spi = auxspicnt_ & 0x2000;
            if ((!cs && csOld) || (spi && old == 0 && !cs)) backup_.requestReset();
        }
        if (mask & 0x00FF0000u) {   // AUXSPIDATA: every write goes to the backup chip, whatever the control bits say
            auxData_ = backup_.xfer((uint8_t)(v >> 16));
            auxspicnt_ &= ~0x80u;
        }
        return;
    case 0x138:
        if (c == 1) { if (mask & 0xFFFF) { rtc_.setElapsed((double)now_ / 67027964.0); rtc_.write((uint16_t)(v & 0xFFFF)); } return; }
        break;
    case 0x1C0: if (c == 1) { spiWrite(v, mask); return; } break;
    case 0x1A4: {
        uint32_t old = romctrl_;
        uint32_t nv = (old & ~mask) | (v & mask);
        nv = (nv & ~(1u << 23)) | (old & (1u << 23));
        if (old & (1u << 31)) nv |= 1u << 31;  // busy: start bit can't be re-triggered
        romctrl_ = nv;
        if (!(old >> 31) && (nv >> 31)) cartStart(c);
        return;
    }
    case 0x060:   // DISP3DCNT: bits 12 and 13 are error flags, cleared by writing 1
        if (c == 0) { uint32_t keep = rawRead(c, a) & ~(v & mask & 0x3000u); rawWrite(c, a, v, mask & ~0x3000u); rawWrite(c, a, keep, 0x3000u); return; }
        break;
    case 0x208: if (mask & 1) irq_[c].ime = v & 1; updateIrq(); return;
    case 0x210: irq_[c].ie = (irq_[c].ie & ~mask) | (v & mask); updateIrq(); return;
    case 0x214: irq_[c].ifl &= ~(v & mask); updateIrq(); return;
    case 0x240:   // VRAMCNT_A..D
        if (c == 0) for (int k = 0; k < 4; k++) if (mask & (0xFFu << (8 * k))) { mem.vram.setCnt(k, (uint8_t)(v >> (8 * k))); logVramCnt(c, k, (uint8_t)(v >> (8 * k))); }
        rawWrite(c, a, v, mask);
        return;
    case 0x244:   // VRAMCNT_E..G and WRAMCNT
        if (c == 0) {
            for (int k = 0; k < 3; k++) if (mask & (0xFFu << (8 * k))) { mem.vram.setCnt(4 + k, (uint8_t)(v >> (8 * k))); logVramCnt(c, 4 + k, (uint8_t)(v >> (8 * k))); }
            if (mask & 0xFF000000u) mem.wramcnt = (v >> 24) & 3;
        }
        rawWrite(c, a, v, mask & 0x00FFFFFFu);
        return;
    case 0x248:   // VRAMCNT_H, I
        if (c == 0) for (int k = 0; k < 2; k++) if (mask & (0xFFu << (8 * k))) { mem.vram.setCnt(7 + k, (uint8_t)(v >> (8 * k))); logVramCnt(c, 7 + k, (uint8_t)(v >> (8 * k))); }
        rawWrite(c, a, v, mask);
        return;
    case 0x300:
        if (c == 1 && (mask & 0xFF00)) {
            uint8_t hv = (v >> 8) & 0xFF;
            if ((hv & 0xC0) == 0x80 || (hv & 0xC0) == 0xC0) cpu7.halted = true;  // halt / sleep
        }
        rawWrite(c, a, v, mask & 0xFF);
        return;
    default: break;
    }
    rawWrite(c, a, v, mask);
    if (c == 0 && a >= 0x280 && a < 0x2C0) mathUpdate();
    if (c == 0) {   // BG2/BG3 affine reference points (engine A at 0x028.., engine B at 0x1028..)
        uint32_t lo = a & 0xFFF;
        if (lo == 0x28 || lo == 0x2C) gpu2d_.latchRef(a >= 0x1000 ? 1 : 0, 2);
        else if (lo == 0x38 || lo == 0x3C) gpu2d_.latchRef(a >= 0x1000 ? 1 : 0, 3);
    }
}

} // namespace dsemu
