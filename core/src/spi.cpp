#include "spi.h"
#include <algorithm>
#include <cstring>
#include "dsemu/rom.h"   // crc16

namespace dsemu {

namespace {
void put16(std::vector<uint8_t>& v, size_t o, uint16_t x) { v[o] = (uint8_t)x; v[o + 1] = (uint8_t)(x >> 8); }
}

SpiBus::SpiBus() : fw_(0x40000, 0xFF) {
    // Header: user-settings offset (in 8-byte units) and a MAC address.
    put16(fw_, 0x20, 0x3FE00 >> 3);
    const uint8_t mac[6] = {0x00, 0x09, 0xBF, 0x00, 0x00, 0x01};
    std::memcpy(&fw_[0x36], mac, 6);

    for (int copy = 0; copy < 2; copy++) {
        size_t base = 0x3FE00 + copy * 0x100;
        std::memset(&fw_[base], 0, 0x100);
        put16(fw_, base + 0x00, 5);                // version
        fw_[base + 0x02] = 0;                      // favourite color
        fw_[base + 0x03] = 1; fw_[base + 0x04] = 1;// birthday: Jan 1
        const char* name = "Player";
        for (int i = 0; name[i]; i++) put16(fw_, base + 0x06 + i * 2, (uint16_t)name[i]);
        put16(fw_, base + 0x1A, 6);                // nickname length
        // Touch calibration: ADC = pixel * 16 (see touch emulation below)
        put16(fw_, base + 0x58, 0x0100); put16(fw_, base + 0x5A, 0x0100);   // ADC x1, y1
        fw_[base + 0x5C] = 16; fw_[base + 0x5D] = 16;                       // pixel x1, y1
        put16(fw_, base + 0x5E, 0x0F00); put16(fw_, base + 0x60, 0x0B00);   // ADC x2, y2
        fw_[base + 0x62] = 240; fw_[base + 0x63] = 176;                     // pixel x2, y2
        put16(fw_, base + 0x64, 0x0001);           // language: English
        put16(fw_, base + 0x70, (uint16_t)(1 - copy));   // update counter
        put16(fw_, base + 0x72, crc16(&fw_[base], 0x70));
    }
}

void SpiBus::deselect(int device) {
    if (device == 1) {
        // Commands take effect when chip-select rises (as on the real flash).
        const uint32_t sz = (uint32_t)fw_.size();
        switch (fwCmd_) {
        case 0x06: if (fwState_ != FwIdle) fwWel_ = true; break;
        case 0x04: if (fwState_ != FwIdle) fwWel_ = false; break;
        case 0x0A: case 0x02:   // page write (erase + program) / page program (AND into existing data)
            if (fwState_ == FwWrite && fwWel_) {
                uint32_t base = fwAddr_ & ~0xFFu & (sz - 1);
                uint32_t start = fwPageStart_;
                if (fwCmd_ == 0x0A) std::memset(&fw_[base], 0xFF, 256);
                for (int i = 0; i < fwPageLen_; i++) {
                    uint32_t o = base + ((start + i) & 0xFF);
                    fw_[o] = fwCmd_ == 0x0A ? fwPage_[i] : (uint8_t)(fw_[o] & fwPage_[i]);
                }
            }
            if (fwState_ == FwWrite || fwState_ == FwIgnore) fwWel_ = false;
            break;
        case 0xDB: if (fwState_ == FwIgnore && fwWel_) std::memset(&fw_[fwAddr_ & ~0xFFu & (sz - 1)], 0xFF, 256); if (fwState_ == FwIgnore) fwWel_ = false; break;
        case 0xD8: if (fwState_ == FwIgnore && fwWel_) { uint32_t s = fwAddr_ & ~0xFFFFu & (sz - 1); std::memset(&fw_[s], 0xFF, std::min<uint32_t>(0x10000, sz - s)); } if (fwState_ == FwIgnore) fwWel_ = false; break;
        default: break;
        }
        fwState_ = FwIdle; fwCmd_ = 0; fwPageLen_ = 0;
    }
    else if (device == 0) pwState_ = 0;
    else if (device == 2) tsState_ = 0;
}

uint8_t SpiBus::transfer(int device, uint8_t in, bool hold) {
    uint8_t out = 0;
    switch (device) {
    case 1:   // firmware flash (read-only)
        switch (fwState_) {
        case FwIdle:
            fwCmd_ = in;
            switch (in) {
                case 0x03: case 0x0B: case 0x0A: case 0x02: case 0xDB: case 0xD8:
                    fwState_ = FwAddr; fwAddr_ = 0; fwLeft_ = 3; break;
                case 0x05: fwState_ = FwStatus; break;
                case 0x9F: case 0xAB: fwState_ = FwId; fwIdPos_ = 0; break;
                case 0x06: case 0x04: fwState_ = FwDummy; break;   // acted on at deselect (state just marks 'seen')
                default: fwState_ = FwIgnore; break;
            }
            break;
        case FwAddr:
            fwAddr_ = ((fwAddr_ << 8) | in) & 0xFFFFFF;
            if (--fwLeft_ == 0) {
                switch (fwCmd_) {
                    case 0x03: fwState_ = FwRead; break;
                    case 0x0B: fwState_ = FwDummy; break;
                    case 0x0A: case 0x02: fwState_ = FwWrite; fwPageLen_ = 0; fwPageStart_ = fwAddr_ & 0xFF; break;
                    default: fwState_ = FwIgnore; break;   // erases: wait for deselect
                }
            }
            break;
        case FwDummy:
            if (fwCmd_ == 0x0B) fwState_ = FwRead;   // WREN/WRDI: extra bytes are ignored
            break;
        case FwWrite: if (fwPageLen_ < 256) fwPage_[fwPageLen_++] = in; break;
        case FwRead: out = fw_[fwAddr_ % fw_.size()]; fwAddr_++; break;
        case FwStatus: out = fwWel_ ? 0x02 : 0x00; break;   // never busy (WIP=0); write-enable latch in bit 1
        case FwId: { const uint8_t id[3] = {0x20, 0x40, 0x12}; out = id[fwIdPos_++ % 3]; break; }
        case FwIgnore: break;
        }
        break;

    case 0:   // power management: command byte (bit 7 = read, bits 0-6 = register), then one data byte
        if (pwState_ == 0) { pwRead_ = in & 0x80; pwReg_ = in & 7; pwState_ = 1; }
        else if (pwRead_) out = pwRegs_[pwReg_];
        else pwRegs_[pwReg_] = in;
        break;

    case 2:   // touchscreen controller (TSC2046-like): control byte, then 12-bit result in two bytes
        if (in & 0x80) {
            int ch = (in >> 4) & 7;
            switch (ch) {
                case 1: tsValue_ = touching_ ? (uint16_t)(ty_ * 16) : 0; break;           // Y position
                case 5: tsValue_ = touching_ ? (uint16_t)(tx_ * 16) : 0; break;           // X position
                case 3: tsValue_ = touching_ ? 0x100 : 0; break;                          // Z1 pressure
                case 4: tsValue_ = touching_ ? 0x800 : 0xFFF; break;                      // Z2 pressure
                default: tsValue_ = 0; break;
            }
            tsState_ = 1;
        } else if (tsState_ == 1) { out = (tsValue_ >> 5) & 0x7F; tsState_ = 2; }
        else if (tsState_ == 2) { out = (uint8_t)((tsValue_ << 3) & 0xF8); tsState_ = 3; }
        break;

    default: break;
    }
    if (!hold) deselect(device);
    return out;
}

} // namespace dsemu
