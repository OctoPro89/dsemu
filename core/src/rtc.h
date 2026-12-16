#pragma once
// Seiko-style real-time clock, driven bit-by-bit through the ARM7 register at 0x04000138.
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace dsemu {

class Rtc {
public:
    Rtc();

    // Time = base + emulated seconds. setBase takes seconds since 1970-01-01 (local time).
    void setBase(int64_t localEpochSeconds) { base_ = localEpochSeconds; }
    void setElapsed(double emulatedSeconds) { elapsed_ = emulatedSeconds; }
    void setLocalTime(int year, int month, int day, int hour, int minute, int second);

    // Called when the GAME (not the frontend) sets the date/time, so the log shows what it wrote.
    std::function<void(const std::string&)> onGameSet;

    uint16_t read() const { return reg_; }
    void write(uint16_t v);

private:
    int64_t now() const { return base_ + (int64_t)(elapsed_ - elapsedAtSet_); }
    void beginCommand(uint8_t cmd);
    void byteReceived(uint8_t b);
    void fillOutput(int reg);
    void applyWrite(int reg);

    int64_t base_ = 0;
    double elapsed_ = 0;
    double elapsedAtSet_ = 0;   // emulated uptime when base_ was last set, so a clock write by the game isn't re-added to the uptime
    uint16_t reg_ = 0;

    enum Phase { Command, Input, Output, Done } phase_ = Done;
    bool msbFirst_ = false;
    int regIdx_ = 0, bitCount_ = 0, byteIdx_ = 0;
    uint8_t shift_ = 0;
    std::vector<uint8_t> out_, in_;
    size_t inExpected_ = 0;

    uint8_t status1_ = 0x02, status2_ = 0, adjust_ = 0, free_ = 0;
    uint8_t alarm1_[3] = {}, alarm2_[3] = {};
};

} // namespace dsemu
