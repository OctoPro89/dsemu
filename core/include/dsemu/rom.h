#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace dsemu {

// Parsed NDS cartridge header (layout per GBATEK "DS Cartridge Header").
struct RomHeader {
    std::string title;      // 12 chars
    std::string gameCode;   // 4 chars
    std::string makerCode;  // 2 chars
    uint8_t  unitCode = 0;  // 0=NDS, 2=NDS+DSi, 3=DSi only
    uint8_t  deviceCapacity = 0;
    uint8_t  romVersion = 0;

    struct Binary { uint32_t romOffset, entry, ramAddress, size; };
    Binary arm9{}, arm7{};

    uint32_t fntOffset = 0, fntSize = 0;
    uint32_t fatOffset = 0, fatSize = 0;
    uint32_t iconTitleOffset = 0;
    uint32_t usedRomSize = 0;
    uint16_t headerCrcStored = 0;
    uint16_t headerCrcComputed = 0;
};

enum class RomError { None, TooSmall, BadBinaryBounds };

// Parses and validates a header. Pure function over bytes: no file I/O here,
// so it works unchanged on every platform.
RomError parseRomHeader(const std::vector<uint8_t>& rom, RomHeader& out);

uint16_t crc16(const uint8_t* data, size_t len);  // CRC-16/MODBUS variant used by NDS
const char* romErrorString(RomError e);

} // namespace dsemu
