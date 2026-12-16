#include "rtc.h"
#include <cstdio>

namespace dsemu {

namespace {
int64_t daysFromCivil(int y, int m, int d) {
    y -= m <= 2;
    int64_t era = (y >= 0 ? y : y - 399) / 400;
    int64_t yoe = y - era * 400;
    int64_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}
void civilFromDays(int64_t z, int& y, int& m, int& d) {
    z += 719468;
    int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    int64_t doe = z - era * 146097;
    int64_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    int64_t yy = yoe + era * 400;
    int64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    int64_t mp = (5 * doy + 2) / 153;
    d = (int)(doy - (153 * mp + 2) / 5 + 1);
    m = (int)(mp < 10 ? mp + 3 : mp - 9);
    y = (int)(yy + (m <= 2));
}
uint8_t bcd(int v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }
int unbcd(uint8_t v) { return (v >> 4) * 10 + (v & 15); }
uint8_t rev8(uint8_t b) { uint8_t r = 0; for (int i = 0; i < 8; i++) if (b & (1 << i)) r |= 1 << (7 - i); return r; }
}

Rtc::Rtc() { setLocalTime(2024, 1, 1, 12, 0, 0); }

void Rtc::setLocalTime(int y, int mo, int d, int h, int mi, int s) {
    base_ = daysFromCivil(y, mo, d) * 86400 + h * 3600 + mi * 60 + s;
    elapsedAtSet_ = elapsed_;
}

void Rtc::fillOutput(int reg) {
    out_.clear();
    int64_t t = now();
    int64_t days = t >= 0 ? t / 86400 : -((-t + 86399) / 86400);
    int64_t sod = t - days * 86400;
    int y, mo, d; civilFromDays(days, y, mo, d);
    int h = (int)(sod / 3600), mi = (int)(sod / 60 % 60), s = (int)(sod % 60);
    int wd = (int)(((days + 4) % 7 + 7) % 7);
    uint8_t hourByte;
    if (status1_ & 0x02) hourByte = bcd(h);                            // 24-hour mode
    else hourByte = (uint8_t)(bcd(h % 12) | (h >= 12 ? 0x40 : 0));     // 12-hour mode: PM flag
    switch (reg) {
        case 0: out_ = {status1_}; break;
        case 1: out_ = {status2_}; break;
        case 2: out_ = {bcd(y % 100), bcd(mo), bcd(d), bcd(wd), hourByte, bcd(mi), bcd(s)}; break;
        case 3: out_ = {hourByte, bcd(mi), bcd(s)}; break;
        case 4: out_ = {alarm1_[0], alarm1_[1], alarm1_[2]}; break;
        case 5: out_ = {alarm2_[0], alarm2_[1], alarm2_[2]}; break;
        case 6: out_ = {adjust_}; break;
        default: out_ = {free_}; break;
    }
}

void Rtc::applyWrite(int reg) {
    switch (reg) {
        case 0: status1_ = in_[0]; break;
        case 1: status2_ = in_[0]; break;
        case 2: {   // date and time
            int y = 2000 + unbcd(in_[0]), mo = unbcd(in_[1]) ? unbcd(in_[1]) : 1, d = unbcd(in_[2]) ? unbcd(in_[2]) : 1;
            int h = unbcd(in_[4] & 0x3F), mi = unbcd(in_[5]), s = unbcd(in_[6] & 0x7F);
            if (!(status1_ & 0x02) && (in_[4] & 0x40)) h += 12;
            setLocalTime(y, mo, d, h, mi, s);
            if (onGameSet) { char b[96]; std::snprintf(b, sizeof b, "RTC: game set the date/time to %04d-%02d-%02d %02d:%02d:%02d (raw %02X %02X %02X %02X %02X %02X %02X)", y, mo, d, h, mi, s, in_[0], in_[1], in_[2], in_[3], in_[4], in_[5], in_[6]); onGameSet(b); }
            break;
        }
        case 3: {   // time of day only
            int64_t t = now();
            int64_t days = t >= 0 ? t / 86400 : -((-t + 86399) / 86400);
            int h = unbcd(in_[0] & 0x3F), mi = unbcd(in_[1]), s = unbcd(in_[2] & 0x7F);
            if (!(status1_ & 0x02) && (in_[0] & 0x40)) h += 12;
            base_ = days * 86400 + h * 3600 + mi * 60 + s; elapsedAtSet_ = elapsed_;
            if (onGameSet) { char b[64]; std::snprintf(b, sizeof b, "RTC: game set the time of day to %02d:%02d:%02d", h, mi, s); onGameSet(b); }
            break;
        }
        case 4: for (int i = 0; i < 3; i++) alarm1_[i] = in_[i]; break;
        case 5: for (int i = 0; i < 3; i++) alarm2_[i] = in_[i]; break;
        case 6: adjust_ = in_[0]; break;
        default: free_ = in_[0]; break;
    }
}

void Rtc::beginCommand(uint8_t b) {
    uint8_t cmd;
    if ((b & 0xF0) == 0x60) { msbFirst_ = false; cmd = b; }
    else if ((b & 0x0F) == 0x06) { msbFirst_ = true; cmd = rev8(b); }   // chip also accepts MSB-first bit order
    else { phase_ = Done; return; }
    regIdx_ = (cmd >> 1) & 7;
    if (cmd & 1) { fillOutput(regIdx_); byteIdx_ = 0; bitCount_ = 0; phase_ = Output; }
    else {
        static const size_t kLen[8] = {1, 1, 7, 3, 3, 3, 1, 1};
        inExpected_ = kLen[regIdx_]; in_.clear(); phase_ = Input;
    }
}

void Rtc::byteReceived(uint8_t b) {
    // Data bytes are always transferred LSB-first, whichever command form the game used (desmume rtc.cpp: only the command
    // is normalised). Reversing the data too gave Pokemon Black 2 bit-reversed times: 2026-12-14 22:53 read as 2064-08-28 4:00.
    if (phase_ == Input) {
        in_.push_back(b);
        if (in_.size() == inExpected_) { applyWrite(regIdx_); phase_ = Done; }
    }
}

void Rtc::write(uint16_t v) {
    bool cs = v & 4, sck = v & 2, bit = v & 1;
    bool oldCs = reg_ & 4, oldSck = reg_ & 2;
    bool cpuDrives = v & 0x10;   // bit 4: data direction (1 = CPU -> RTC)
    uint16_t chipBit = reg_ & 1;
    reg_ = (uint16_t)((v & ~1u) | (cpuDrives ? (v & 1u) : chipBit));
    if (!cs) { phase_ = Done; return; }
    if (!oldCs) { phase_ = Command; bitCount_ = 0; shift_ = 0; }

    if (phase_ == Command || phase_ == Input) {
        if (!oldSck && sck) {   // rising edge: the chip samples the data line
            shift_ |= (uint8_t)(bit << bitCount_);
            if (++bitCount_ == 8) {
                uint8_t b = shift_; shift_ = 0; bitCount_ = 0;
                if (phase_ == Command) beginCommand(b); else byteReceived(b);
            }
        }
    } else if (phase_ == Output) {
        if (oldSck && !sck) {   // falling edge: the chip presents the next bit
            if (byteIdx_ < (int)out_.size()) {
                uint8_t byte = out_[byteIdx_];
                int bi = bitCount_;
                reg_ = (uint16_t)((reg_ & ~1u) | ((byte >> bi) & 1));
                if (++bitCount_ == 8) { bitCount_ = 0; byteIdx_++; }
            }
        }
    }
}

} // namespace dsemu
