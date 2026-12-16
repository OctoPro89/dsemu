#include "dsemu/rom.h"

namespace dsemu {

static uint32_t rd32(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | (uint32_t(p[3]) << 24); }
static uint16_t rd16(const uint8_t* p) { return uint16_t(p[0] | (p[1] << 8)); }

static std::string cstr(const uint8_t* p, size_t n) {
    std::string s(reinterpret_cast<const char*>(p), n);
    size_t end = s.find('\0');
    if (end != std::string::npos) s.resize(end);
    return s;
}

uint16_t crc16(const uint8_t* d, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : (crc >> 1);
    }
    return crc;
}

RomError parseRomHeader(const std::vector<uint8_t>& rom, RomHeader& h) {
    if (rom.size() < 0x200) return RomError::TooSmall;
    const uint8_t* p = rom.data();
    h.title = cstr(p + 0x000, 12);
    h.gameCode = cstr(p + 0x00C, 4);
    h.makerCode = cstr(p + 0x010, 2);
    h.unitCode = p[0x012];
    h.deviceCapacity = p[0x014];
    h.romVersion = p[0x01E];
    h.arm9 = { rd32(p + 0x20), rd32(p + 0x24), rd32(p + 0x28), rd32(p + 0x2C) };
    h.arm7 = { rd32(p + 0x30), rd32(p + 0x34), rd32(p + 0x38), rd32(p + 0x3C) };
    h.fntOffset = rd32(p + 0x40); h.fntSize = rd32(p + 0x44);
    h.fatOffset = rd32(p + 0x48); h.fatSize = rd32(p + 0x4C);
    h.iconTitleOffset = rd32(p + 0x68);
    h.usedRomSize = rd32(p + 0x80);
    h.headerCrcStored = rd16(p + 0x15E);
    h.headerCrcComputed = crc16(p, 0x15E);

    auto inBounds = [&](const RomHeader::Binary& b) {
        return uint64_t(b.romOffset) + b.size <= rom.size();
    };
    if (!inBounds(h.arm9) || !inBounds(h.arm7)) return RomError::BadBinaryBounds;
    return RomError::None;
}

const char* romErrorString(RomError e) {
    switch (e) {
        case RomError::None: return "ok";
        case RomError::TooSmall: return "file too small to be an NDS ROM";
        case RomError::BadBinaryBounds: return "ARM9/ARM7 binary extends past end of file";
    }
    return "?";
}

} // namespace dsemu
