#include "backup.h"
#include <algorithm>
#include <cstring>
#include <cstdio>
#include <iterator>

namespace dsemu {

void BackupChip::configure(Kind k, size_t size) {
    kind_ = k;
    data_.assign(k == Kind::None ? 0 : size, 0xFF);
    dirty_ = false;
    com_ = 0; wel_ = false; addr_ = 0; addrCount_ = 0; writeProtect_ = 0; resetPending_ = false; traceLines_ = 0;
    std::fill(std::begin(cmdCount_), std::end(cmdCount_), 0u);
}

void BackupChip::load(const std::vector<uint8_t>& d) {
    if (kind_ == Kind::None) return;
    std::fill(data_.begin(), data_.end(), 0xFF);
    std::copy(d.begin(), d.begin() + std::min(d.size(), data_.size()), data_.begin());
    dirty_ = false;
}

std::string BackupChip::describe() const {
    const char* n = kind_ == Kind::Eeprom ? "EEPROM" : kind_ == Kind::Flash ? "Flash" : kind_ == Kind::Fram ? "FRAM" : nullptr;
    if (!n) return "no backup memory";
    size_t s = data_.size();
    return std::string(n) + " " + (s >= 1024 ? std::to_string(s / 1024) + " KB" : std::to_string(s) + " B");
}

std::string BackupChip::commandStats() const {
    std::string s;
    char b[32];
    for (int i = 0; i < 256; i++)
        if (cmdCount_[i]) { std::snprintf(b, sizeof b, "%s0x%02X x%u", s.empty() ? "" : ", ", i, cmdCount_[i]); s += b; }
    return s.empty() ? "no commands yet" : s;
}

void BackupChip::noteCommand(uint8_t op) {
    if (cmdCount_[op]++ != 0 || !log) return;
    bool known = op == 0x00 || op == 0x01 || op == 0x02 || op == 0x03 || op == 0x04 || op == 0x05 || op == 0x06 || op == 0x08 || op == 0x0A || op == 0x0B;
    char b[96];
    std::snprintf(b, sizeof b, "backup: game used command 0x%02X for the first time%s", op, known ? "" : "  (not handled, as in DeSmuME)");
    log(b);
}

uint8_t BackupChip::xfer(uint8_t in) {
    if (kind_ == Kind::None) return 0xFF;
    if (com_ == 0) {
        addrSize_ = data_.size() == 512 ? 1 : data_.size() <= 65536 ? 2 : 3;
        if (kind_ == Kind::Flash) addrSize_ = 3;
        txnLen_ = 0;
    }
    uint8_t r = dataCommand(in);
    txnLen_++;
    if (resetPending_) {
        if (log && (com_ == 0x02 || com_ == 0x03) && traceLines_ < 400) {
            traceLines_++;
            char b[96];
            std::snprintf(b, sizeof b, "backup: %s addr=0x%05X bytes=%u%s", com_ == 0x02 ? "WRITE" : "read", txnAddr_,
                          txnLen_ > (uint32_t)addrSize_ + 1 ? txnLen_ - addrSize_ - 1 : 0, com_ == 0x02 && !wel_ ? " (WEL clear: ignored)" : "");
            log(b);
        }
        com_ = 0; resetPending_ = false;
    }
    return r;
}

uint8_t BackupChip::dataCommand(uint8_t val) {
    const size_t size = data_.size();
    switch (com_) {
    case 0x01: writeProtect_ = val & 0xFC; return val;                    // write status
    case 0x02: case 0x03:                                                  // write / read ("low"; 0x0A/0x0B are mapped onto these)
        if (addrCount_ < addrSize_) {
            addr_ = (addr_ << 8) | val; addrCount_++;
            return 0xFF;
        }
        if (addrSize_ == 1) addr_ &= 0x1FF;
        if (addrCount_ == addrSize_) { txnAddr_ = addr_; addrCount_++; }   // remember where the data phase began
        if (com_ == 0x03) val = data_[addr_ % size];
        else if (wel_) { data_[addr_ % size] = val; dirty_ = true; }       // plain overwrite: no AND, no erase, WEL stays set
        addr_++;
        return val;
    case 0x05: return (uint8_t)((wel_ ? 2 : 0) | writeProtect_);          // never busy
    case 0x08: return 0xAA;                                                // Pokemon IrDA probe
    case 0: break;
    default: return val;                                                   // unhandled command: ignore the rest
    }
    // no current command: this byte is one
    noteCommand(val);
    com_ = val;
    switch (val) {
        case 0x00: com_ = 0; break;
        case 0x01: break;
        case 0x04: wel_ = false; break;
        case 0x05: break;
        case 0x06: wel_ = true; break;
        case 0x08: return 0xAA;
        case 0x02: case 0x03: addr_ = 0; addrCount_ = 0; break;
        case 0x0A: case 0x0B:
            com_ = val == 0x0A ? 0x02 : 0x03;
            addr_ = addrSize_ == 1 ? 1 : 0; addrCount_ = 0;                // A8 of the 512 B EEPROM rides in the command
            break;
        default: break;
    }
    return 0xFF;
}

// ----------------------------------------------------------------------------- detection
bool BackupChip::detect(const std::vector<uint8_t>& rom, const RomHeader& h, size_t savedSize,
                        Kind& kind, size_t& size, std::string& why) {
    auto has = [&](const char* s) {
        size_t n = std::strlen(s);
        return std::search(rom.begin(), rom.end(), s, s + n) != rom.end();
    };

    // Known games: the chip cannot be probed from the ROM (the type is a compile-time constant inside the game's
    // card library), so this table is authoritative. It wins over the size of an existing .sav file.
    // Types follow the common DS save database: EEPROM 8 KB / 64 KB, Flash 256 KB / 512 KB.
    struct Known { const char* code; Kind kind; size_t size; };
    static const Known kKnown[] = {
        {"AMC", Kind::Flash,  256 * 1024},   // Mario Kart DS
        {"ADM", Kind::Flash,  256 * 1024},   // Animal Crossing: Wild World
        {"AMH", Kind::Flash,  256 * 1024},   // Metroid Prime Hunters
        {"A2D", Kind::Eeprom, 8 * 1024},     // New Super Mario Bros.
        {"AYW", Kind::Eeprom, 8 * 1024},     // Yoshi's Island DS
        {"CLJ", Kind::Eeprom, 8 * 1024},     // Mario & Luigi: Bowser's Inside Story
        {"YKW", Kind::Eeprom, 64 * 1024},    // Kirby Super Star Ultra
        {"AZE", Kind::Flash,  512 * 1024},   // Zelda: Phantom Hourglass
        // Pokemon generations 4 and 5
        {"IRE", Kind::Flash, 512 * 1024}, {"IRD", Kind::Flash, 512 * 1024}, {"IRB", Kind::Flash, 512 * 1024},
        {"IRA", Kind::Flash, 512 * 1024}, {"IPK", Kind::Flash, 512 * 1024}, {"IPG", Kind::Flash, 512 * 1024},
        {"CPU", Kind::Flash, 512 * 1024}, {"ADA", Kind::Flash, 512 * 1024}, {"APA", Kind::Flash, 512 * 1024},
    };
    for (const Known& k : kKnown)
        if (h.gameCode.compare(0, 3, k.code) == 0) {
            kind = k.kind; size = k.size; why = "game table";
            return true;
        }

    if (savedSize) {   // otherwise an existing save file tells us the chip
        switch (savedSize) {
            case 512:      kind = Kind::Eeprom; size = 512; break;
            case 8192:     kind = Kind::Eeprom; size = 8192; break;
            case 65536:    kind = Kind::Eeprom; size = 65536; break;
            case 131072:   kind = Kind::Eeprom; size = 131072; break;
            case 32768:    kind = Kind::Fram; size = 32768; break;
            case 262144:   kind = Kind::Flash; size = 262144; break;
            case 524288:   kind = Kind::Flash; size = 524288; break;
            case 1048576:  kind = Kind::Flash; size = 1048576; break;
            case 8388608:  kind = Kind::Flash; size = 8388608; break;
            default: savedSize = 0; break;
        }
        if (savedSize) { why = "size of the existing save file"; return true; }
    }

    if (has("FLASH1M_V")) { kind = Kind::Flash; size = 1024 * 1024; why = "SDK string FLASH1M_V"; return true; }
    if (has("FLASH512_V")) { kind = Kind::Flash; size = 512 * 1024; why = "SDK string FLASH512_V"; return true; }
    if (has("FLASH_V")) { kind = Kind::Flash; size = 256 * 1024; why = "SDK string FLASH_V"; return true; }
    if (has("FRAM_V")) { kind = Kind::Fram; size = 32 * 1024; why = "SDK string FRAM_V"; return true; }
    if (has("EEPROM_V")) { kind = Kind::Eeprom; size = 64 * 1024; why = "SDK string EEPROM_V (size is a guess)"; return true; }
    return false;
}

} // namespace dsemu
