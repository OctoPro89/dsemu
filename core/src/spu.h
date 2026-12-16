#pragma once
// The 16-channel sound unit (ARM7 side). Registers live in the ARM7 raw I/O array at 0x04000400..;
// this class holds playback state and produces one stereo sample every 1024 ARM7 cycles (~32728 Hz).
#include <cstdint>
#include <cstring>
#include <vector>
#include "arm_cpu.h"

namespace dsemu {

class Spu {
public:
    static constexpr double kSampleRate = 33513982.0 / 1024.0;

    Spu(std::vector<uint8_t>& io7, IBus& bus7);

    // SOUNDxCNT written: (re)start the channel when the start bit goes 0 -> 1
    void cntWritten(int ch, uint32_t oldCnt, uint32_t newCnt);
    bool busy(int ch) const { return ch_[ch].playing; }

    void tick(int16_t& left, int16_t& right);   // advance one output sample

    // Sound capture (SNDCAP0CNT/SNDCAP1CNT at 0x508/0x509, DAD 0x510/0x518, LEN 0x514/0x51C). Games such as Mario Kart DS
    // and New Super Mario Bros. record the mixer into RAM and replay it through channels 1 and 3 (reverb); with the mixer
    // bypassed (SOUNDCNT bits 8-13) nothing is audible unless capture works.
    void capCtrlWritten(uint32_t mask);          // control byte(s) written; mask says which of the two bytes
    uint16_t capStatus() const;                  // bit 7 (capture 0) and bit 15 (capture 1): still running

private:
    struct Chan {
        bool playing = false;
        uint32_t sad = 0, loopStart = 0, end = 0, pos = 0;   // in samples
        uint32_t acc = 0;                                     // timer ticks accumulated
        int fmt = 0, repeat = 0;
        int16_t cur = 0;
        int pcm = 0, idx = 0, loopPcm = 0, loopIdx = 0;      // ADPCM state
        uint32_t lfsr = 0x7FFF; int duty = 0;
    };

    uint32_t r32(uint32_t off) const { uint32_t v; std::memcpy(&v, &io_[0x400 + off], 4); return v; }
    uint16_t r16(uint32_t off) const { uint16_t v; std::memcpy(&v, &io_[0x400 + off], 2); return v; }
    void stepChannel(int ch);

    std::vector<uint8_t>& io_;
    IBus& bus_;
    Chan ch_[16];
    struct Cap {
        bool running = false; uint32_t curDad = 0, maxDad = 0, acc = 0;
        int32_t fifo[16] = {}; int fifoN = 0, fifoHead = 0;
    } cap_[2];
    void stepCapture(int which, int32_t mixSample, const int32_t* chanOut);
};

} // namespace dsemu
