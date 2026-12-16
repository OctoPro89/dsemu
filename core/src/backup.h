#pragma once
// Cartridge backup ("save") memory behind the AUXSPI port: EEPROM, FLASH and FRAM chips.
// The command handling mirrors DeSmuME's BackupDevice (mc.cpp), which is known to work with real games.
#include <cstdint>
#include <functional>
#include <string>
#include <vector>
#include "dsemu/rom.h"

namespace dsemu {

class BackupChip {
public:
    enum class Kind { None, Eeprom, Flash, Fram };

    void configure(Kind k, size_t size);              // allocates (erased = 0xFF)
    Kind kind() const { return kind_; }
    size_t size() const { return data_.size(); }
    void load(const std::vector<uint8_t>& d);         // copy a save file into the chip
    const std::vector<uint8_t>& data() const { return data_; }
    bool dirty() const { return dirty_; }
    void clearDirty() { dirty_ = false; }
    std::string describe() const;

    // Diagnostics: every opcode the game sends is counted, and the first use of each is reported through `log`.
    std::function<void(const std::string&)> log;
    std::string commandStats() const;                 // e.g. "0x03 x812, 0x06 x9"

    // One byte over the SPI bus. hold = chip select stays asserted after this byte (command state resets when clear).
    // DeSmuME semantics: AUXSPIDATA writes always reach the chip. A hold-bit falling edge in AUXSPICNT
    // (see NdsSystem::writeReg) calls requestReset(); the command state then clears right after the NEXT byte.
    uint8_t xfer(uint8_t in);
    void requestReset() { resetPending_ = true; }
    uint8_t xfer(uint8_t in, bool hold) { if (!hold) requestReset(); return xfer(in); }   // convenience for tests

    // Decide which chip a game has. Priority: built-in game table, size of an existing save file, then version
    // strings the Nintendo SDK embeds in the ROM. Returns false if nothing matches.
    static bool detect(const std::vector<uint8_t>& rom, const RomHeader& h, size_t savedSize,
                       Kind& kind, size_t& size, std::string& why);

private:
    uint8_t dataCommand(uint8_t in);
    void noteCommand(uint8_t op);

    Kind kind_ = Kind::None;
    std::vector<uint8_t> data_;
    bool dirty_ = false;

    uint8_t com_ = 0;          // current command, 0 = waiting for one
    uint32_t addr_ = 0;
    int addrCount_ = 0;
    int addrSize_ = 2;         // EEPROM 512 B: 1, EEPROM/FRAM up to 64 KB: 2, larger and Flash: 3
    bool wel_ = false;
    uint8_t writeProtect_ = 0;
    uint32_t cmdCount_[256] = {};
    bool resetPending_ = false;
    uint32_t txnLen_ = 0, txnAddr_ = 0, traceLines_ = 0;
};

} // namespace dsemu
