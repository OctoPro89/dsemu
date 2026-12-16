#pragma once
// ARM7 SPI bus: firmware flash, power-management chip and touchscreen controller.
// No real firmware dump is needed: we synthesise a 256 KB image holding a plausible user-settings block
// (name, language, touch calibration) that the BIOS/games read.
#include <cstdint>
#include <vector>

namespace dsemu {

class SpiBus {
public:
    SpiBus();

    // device: 0 power management, 1 firmware, 2 touchscreen. hold = chip select stays asserted.
    uint8_t transfer(int device, uint8_t in, bool hold);

    void setTouch(bool down, int x, int y) { touching_ = down; tx_ = x; ty_ = y; }   // x 0..255, y 0..191

    const uint8_t* userSettings() const { return &fw_[0x3FE00]; }   // 0x70 valid bytes
    const std::vector<uint8_t>& firmware() const { return fw_; }

private:
    void deselect(int device);

    std::vector<uint8_t> fw_;
    bool touching_ = false;
    int tx_ = 0, ty_ = 0;

    // firmware flash
    enum { FwIdle, FwAddr, FwDummy, FwRead, FwStatus, FwId, FwWrite, FwIgnore } fwState_ = FwIdle;
    bool fwWel_ = false;                 // write-enable latch (status bit 1)
    uint8_t fwPage_[256]; int fwPageLen_ = 0; uint32_t fwPageStart_ = 0;   // bytes clocked in for a page write/program
    uint8_t fwCmd_ = 0; uint32_t fwAddr_ = 0; int fwLeft_ = 0, fwIdPos_ = 0;
    // power management
    int pwState_ = 0; uint8_t pwReg_ = 0; bool pwRead_ = false; uint8_t pwRegs_[8] = {0, 0, 0, 0, 0x4F, 0, 0, 0};
    // touchscreen
    int tsState_ = 0; uint16_t tsValue_ = 0;
};

} // namespace dsemu
