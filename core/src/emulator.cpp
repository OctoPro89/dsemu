#include <chrono>
#include <ctime>
#include <cstdio>
#include "dsemu/emulator.h"
#include <cstring>
#include "system.h"
#include "dsemu/diag.h"

namespace dsemu {

struct Emulator::Impl {
    NdsSystem sys;
    std::vector<uint8_t> bios9, bios7;   // real BIOS dumps, if the user supplied them
    std::function<void(const std::string&)> log;
    std::vector<uint8_t> save;           // save file contents supplied before loadRom()
    SaveKind saveKind = SaveKind::Auto;
    size_t saveBytes = 0;

    RomHeader hdr;
    bool loaded = false;
    InputState input;
    uint64_t frames = 0;
    double frameMsTotal = 0, frameMsWorst = 0;   // host time spent inside runFrame, for the diagnostic report
    uint32_t fb[2][kScreenW * kScreenH] = {};   // black, shown until a ROM is loaded
};

namespace {
// Start the emulated real-time clock at the host's local time. Without this every launch began at the same fixed date,
// so timestamps the game wrote into its save (play time, save date) were in the future on the next launch and
// Pokemon Black 2 rejected its own save ("New Game" with no "Continue").
void hostLocalTime(int& y, int& mo, int& d, int& h, int& mi, int& s) {
    std::time_t t = std::time(nullptr);
    std::tm tmv{};
#ifdef _WIN32
    localtime_s(&tmv, &t);
#else
    localtime_r(&t, &tmv);
#endif
    y = tmv.tm_year + 1900; mo = tmv.tm_mon + 1; d = tmv.tm_mday; h = tmv.tm_hour; mi = tmv.tm_min; s = tmv.tm_sec;
}
}

Emulator::Emulator() : impl_(new Impl) {}
Emulator::~Emulator() = default;

bool Emulator::setBios(std::vector<uint8_t> arm9, std::vector<uint8_t> arm7) {
    if (arm9.size() != 4096 || arm7.size() != 16384) return false;
    impl_->bios9 = std::move(arm9);
    impl_->bios7 = std::move(arm7);
    return true;
}
void Emulator::clearBios() { impl_->bios9.clear(); impl_->bios7.clear(); }
bool Emulator::usingRealBios() const { return impl_->sys.usingRealBios(); }
void Emulator::setLogHandler(std::function<void(const std::string&)> fn) { impl_->log = fn; impl_->sys.log = std::move(fn); }

RomError Emulator::loadRom(std::vector<uint8_t> rom) {
    RomHeader h;
    RomError e = parseRomHeader(rom, h);
    if (e != RomError::None) return e;

    auto bios9 = std::move(impl_->bios9), bios7 = std::move(impl_->bios7);
    auto log = std::move(impl_->log);
    auto save = std::move(impl_->save);
    SaveKind saveKind = impl_->saveKind; size_t saveBytes = impl_->saveBytes;
    impl_.reset(new Impl);  // fresh hardware state
    impl_->bios9 = bios9; impl_->bios7 = bios7; impl_->log = log;
    impl_->save = save; impl_->saveKind = saveKind; impl_->saveBytes = saveBytes;
    impl_->sys.log = log;
    if (!bios9.empty()) impl_->sys.installRealBios(bios9, bios7);
    impl_->sys.setSaveData(save);
    if (saveKind != SaveKind::Auto) {
        BackupChip::Kind k = saveKind == SaveKind::Eeprom ? BackupChip::Kind::Eeprom : saveKind == SaveKind::Flash ? BackupChip::Kind::Flash
                           : saveKind == SaveKind::Fram ? BackupChip::Kind::Fram : BackupChip::Kind::None;
        impl_->sys.setSaveOverride(k, saveBytes);
    }

    {
        int y, mo, d, hh, mi, ss; hostLocalTime(y, mo, d, hh, mi, ss);
        impl_->sys.setRtcLocalTime(y, mo, d, hh, mi, ss);
    }
    impl_->hdr = h;
    impl_->loaded = true;
    impl_->sys.loadCartridge(std::move(rom), h);
    return RomError::None;
}

void Emulator::loadSave(std::vector<uint8_t> data) { impl_->save = std::move(data); }
void Emulator::setSaveType(SaveKind kind, size_t bytes) { impl_->saveKind = kind; impl_->saveBytes = bytes; }
const std::vector<uint8_t>& Emulator::saveData() const { return impl_->sys.backup().data(); }
bool Emulator::saveDirty() const { return impl_->sys.backup().dirty(); }
void Emulator::clearSaveDirty() { impl_->sys.backup().clearDirty(); }
std::string Emulator::saveDescription() const { return impl_->sys.backup().describe(); }
double Emulator::audioSampleRate() { return Spu::kSampleRate; }

std::string Emulator::diagnose() const {
    if (!impl_->loaded) return "no ROM loaded\n";
    char b[160];
    std::snprintf(b, sizeof b, "host time per emulated frame: average %.2f ms, worst %.2f ms over %llu frames (60 fps needs under 16.7 ms)\n",
                  impl_->frames ? impl_->frameMsTotal / (double)impl_->frames : 0.0, impl_->frameMsWorst, (unsigned long long)impl_->frames);
    return impl_->sys.diagnose() + b;
}

const RomHeader& Emulator::header() const { return impl_->hdr; }
bool Emulator::romLoaded() const { return impl_->loaded; }
void Emulator::setInput(const InputState& in) { impl_->input = in; }
uint64_t Emulator::frameCount() const { return impl_->frames; }

CpuSnapshot Emulator::debugCpu(int which) const {
    const ArmCpu& c = which == 9 ? impl_->sys.cpu9 : impl_->sys.cpu7;
    CpuSnapshot s;
    for (int i = 0; i < 16; i++) s.r[i] = c.r[i];
    s.r[15] = c.pc();
    s.cpsr = c.cpsrValue(); s.thumb = c.thumb(); s.halted = c.halted;
    return s;
}

uint32_t Emulator::debugRead32(int which, uint32_t addr) {
    return which == 9 ? impl_->sys.bus9.read32(addr) : impl_->sys.bus7.read32(addr);
}

void Emulator::runFrame() {
    auto& I = *impl_;
    if (I.loaded) {
        I.sys.setKeys(I.input.buttons, I.input.touching, I.input.touchX, I.input.touchY);
#if DSEMU_DIAG
        auto t0 = std::chrono::steady_clock::now();
        I.sys.runFrame();
        double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        I.frameMsTotal += ms;
        if (ms > I.frameMsWorst) I.frameMsWorst = ms;
#else
        I.sys.runFrame();
#endif
    }
    I.frames++;
}

const uint32_t* Emulator::framebuffer(Screen s) const {
    if (!impl_->loaded) return impl_->fb[0];   // all black
    int top = impl_->sys.topEngine();
    return impl_->sys.framebuffer(s == Screen::Top ? top : 1 - top);
}

size_t Emulator::readAudio(int16_t* out, size_t maxFrames) {
    if (!impl_->loaded) return 0;
    return impl_->sys.readAudio(out, maxFrames);
}

} // namespace dsemu
