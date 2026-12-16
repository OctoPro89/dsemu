#pragma once
// Public API of the emulator core. Frontends (Win32, iOS, WASM, ...) only
// talk to the core through this header. The core never touches the OS:
//   * ROM/save data come in as byte vectors
//   * video comes out as a pointer to RGBA pixels
//   * audio comes out through a pull function
//   * input goes in as a plain struct
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include "dsemu/rom.h"

namespace dsemu {

constexpr int kScreenW = 256;
constexpr int kScreenH = 192;
constexpr int kAudioRate = 32768;  // DS SPU native output rate

enum Button : uint16_t {
    BtnA = 1 << 0, BtnB = 1 << 1, BtnSelect = 1 << 2, BtnStart = 1 << 3,
    BtnRight = 1 << 4, BtnLeft = 1 << 5, BtnUp = 1 << 6, BtnDown = 1 << 7,
    BtnR = 1 << 8, BtnL = 1 << 9, BtnX = 1 << 10, BtnY = 1 << 11,
};

struct InputState {
    uint16_t buttons = 0;     // bitmask of Button
    bool touching = false;
    uint8_t touchX = 0, touchY = 0;  // 0..255, 0..191 (bottom-screen coordinates)
};

enum class Screen { Top, Bottom };

enum class SaveKind { Auto, None, Eeprom, Flash, Fram };

// Read-only view of a CPU for debuggers/tests. r[15] is the address of the next instruction.
struct CpuSnapshot {
    uint32_t r[16];
    uint32_t cpsr;
    bool thumb;
    bool halted;
};

class Emulator {
public:
    Emulator();
    ~Emulator();

    // Optional: use real BIOS dumps instead of the built-in HLE BIOS. Call before loadRom().
    // arm9 must be exactly 4096 bytes (biosnds9.bin), arm7 exactly 16384 bytes (biosnds7.bin).
    // Returns false (and keeps HLE) if the sizes are wrong.
    bool setBios(std::vector<uint8_t> arm9, std::vector<uint8_t> arm7);
    void clearBios();
    bool usingRealBios() const;

    // Receives diagnostics such as "unhandled SWI". May be called from within runFrame().
    void setLogHandler(std::function<void(const std::string&)> fn);

    // --- Save games. Call before loadRom().
    // loadSave: contents of an existing save file (its size also identifies the chip type).
    // setSaveType: force a chip instead of auto-detecting it (Auto = detect).
    void loadSave(std::vector<uint8_t> data);
    void setSaveType(SaveKind kind, size_t bytes);
    // After loadRom(): current backup memory contents. Persist them when saveDirty() is true, then clearSaveDirty().
    const std::vector<uint8_t>& saveData() const;
    bool saveDirty() const;
    void clearSaveDirty();
    std::string saveDescription() const;   // e.g. "Flash 512 KB"

    // Takes ownership of the bytes. Returns RomError::None on success.
    RomError loadRom(std::vector<uint8_t> rom);
    const RomHeader& header() const;
    bool romLoaded() const;

    void setInput(const InputState& in);

    // Emulate one video frame (~59.8 Hz on hardware).
    void runFrame();

    // 256x192 pixels, 0xAABBGGRR little-endian (R in the low byte), valid until next runFrame().
    const uint32_t* framebuffer(Screen s) const;

    // Copies up to maxFrames stereo frames (L,R interleaved int16) into out and returns how many were
    // available (it never pads). The hardware produces audioSampleRate() frames per emulated second.
    size_t readAudio(int16_t* out, size_t maxFrames);
    static double audioSampleRate();

    uint64_t frameCount() const;

    // Multi-line text report (CPU state, hottest code addresses, recent hardware accesses, warnings) for debugging hangs.
    std::string diagnose() const;

    // Debugging. which = 9 (ARM9) or 7 (ARM7).
    CpuSnapshot debugCpu(int which) const;
    uint32_t debugRead32(int which, uint32_t addr);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace dsemu
