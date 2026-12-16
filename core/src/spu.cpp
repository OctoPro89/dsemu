#include "spu.h"
#include <algorithm>
#include <cstring>

namespace dsemu {

namespace {
const int kStepTable[89] = {
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118,
    130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166,
    1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845,
    8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767};
const int kIndexTable[8] = {-1, -1, -1, -1, 2, 4, 6, 8};
const int kDivShift[4] = {0, 1, 2, 4};
}

Spu::Spu(std::vector<uint8_t>& io7, IBus& bus7) : io_(io7), bus_(bus7) {}

void Spu::cntWritten(int ch, uint32_t oldCnt, uint32_t newCnt) {
    Chan& c = ch_[ch];
    (void)oldCnt;
    if (!(newCnt >> 31)) { c.playing = false; return; }
    if (c.playing) return;   // already running

    uint32_t base = (uint32_t)ch * 16;
    c.fmt = (newCnt >> 29) & 3;
    c.repeat = (newCnt >> 27) & 3;
    c.sad = r32(base + 4) & 0x07FFFFFC;
    uint32_t pnt = r16(base + 0xA), len = r32(base + 0xC) & 0x3FFFFF;
    c.acc = 0; c.cur = 0;
    c.playing = true;

    switch (c.fmt) {
    case 0: c.pos = 0; c.loopStart = pnt * 4; c.end = (pnt + len) * 4; break;
    case 1: c.pos = 0; c.loopStart = pnt * 2; c.end = (pnt + len) * 2; break;
    case 2: {
        uint32_t hdr = bus_.read32(c.sad & ~3u);
        c.pcm = (int16_t)(hdr & 0xFFFF);
        c.idx = std::min<int>((hdr >> 16) & 0x7F, 88);
        c.pos = 8; c.loopStart = pnt * 8; c.end = (pnt + len) * 8;
        break;
    }
    default:
        c.pos = 0; c.lfsr = 0x7FFF; c.duty = 0;
        if (ch < 8) c.playing = false;   // PSG/noise exist only on channels 8-15
        break;
    }
    if (c.fmt < 3 && c.end == 0) c.playing = false;
}

void Spu::stepChannel(int ch) {
    Chan& c = ch_[ch];
    switch (c.fmt) {
    case 0: c.cur = (int16_t)((int8_t)bus_.read8(c.sad + c.pos) * 256); c.pos++; break;
    case 1: c.cur = (int16_t)bus_.read16((c.sad + c.pos * 2) & ~1u); c.pos++; break;
    case 2: {
        if (c.pos == c.loopStart) { c.loopPcm = c.pcm; c.loopIdx = c.idx; }
        uint32_t byte = bus_.read8(c.sad + (c.pos >> 1));
        int n = (c.pos & 1) ? (byte >> 4) : (byte & 15);
        int step = kStepTable[c.idx];
        int diff = step >> 3;
        if (n & 1) diff += step >> 2;
        if (n & 2) diff += step >> 1;
        if (n & 4) diff += step;
        c.pcm = (n & 8) ? std::max(-0x7FFF, c.pcm - diff) : std::min(0x7FFF, c.pcm + diff);
        c.idx = std::max(0, std::min(88, c.idx + kIndexTable[n & 7]));
        c.cur = (int16_t)c.pcm;
        c.pos++;
        break;
    }
    default:
        if (ch >= 14) {   // noise: 15-bit LFSR
            bool carry = c.lfsr & 1;
            c.lfsr >>= 1;
            if (carry) { c.lfsr ^= 0x6000; c.cur = -0x7FFF; } else c.cur = 0x7FFF;
        } else {          // PSG square wave, 8 phases per cycle
            int duty = (r32((uint32_t)ch * 16) >> 24) & 7;
            c.duty = (c.duty + 1) & 7;
            c.cur = (duty == 7) ? -0x7FFF : (c.duty >= 7 - duty ? 0x7FFF : -0x7FFF);
        }
        return;
    }
    if (c.pos >= c.end) {
        if (c.repeat == 2) {                                     // one-shot: finished
            c.playing = false;
            io_[0x400 + (uint32_t)ch * 16 + 3] &= 0x7F;          // clear the busy/start bit so the game can retrigger
            return;
        }
        c.pos = c.loopStart;                                     // loop (manual treated as looping)
        if (c.fmt == 2) { c.pcm = c.loopPcm; c.idx = c.loopIdx; }
    }
}

void Spu::tick(int16_t& left, int16_t& right) {
    uint16_t master = r16(0x100);
    int32_t sumL = 0, sumR = 0, c1L = 0, c1R = 0, c3L = 0, c3R = 0;
    int32_t chanOut[4] = {0, 0, 0, 0};   // channels 0-3 after volume and divider, before pan (capture sources)
    for (int ch = 0; ch < 16; ch++) {
        Chan& c = ch_[ch];
        if (!c.playing) continue;
        uint32_t cnt = r32((uint32_t)ch * 16);
        uint32_t tmr = r16((uint32_t)ch * 16 + 8);
        uint32_t period = 0x10000 - tmr;
        c.acc += 512;                              // 1024 ARM7 cycles = 512 timer ticks per output sample
        while (c.acc >= period && c.playing) { c.acc -= period; stepChannel(ch); }

        int vol = cnt & 0x7F, pan = (cnt >> 16) & 0x7F;
        int32_t v = (c.cur * vol) >> 7;
        v >>= kDivShift[(cnt >> 8) & 3];
        if (ch < 4) chanOut[ch] = v;
        int32_t l = (v * (128 - pan)) >> 7, r = (v * pan) >> 7;
        if (ch == 1) { c1L = l; c1R = r; }
        if (ch == 3) { c3L = l; c3R = r; }
        if ((ch == 1 && (master & 0x1000)) || (ch == 3 && (master & 0x2000))) continue;   // muted from the mixer
        sumL += l; sumR += r;
    }
    // Capture runs whether or not the output is enabled; its inputs are the mixer sums (bypassed channels excluded)
    stepCapture(0, sumL, chanOut);
    stepCapture(1, sumR, chanOut);

    if (!(master & 0x8000)) { left = right = 0; return; }

    auto pick = [&](int sel, int32_t mixer, int32_t a, int32_t b) {
        switch (sel) { case 0: return mixer; case 1: return a; case 2: return b; default: return a + b; }
    };
    int32_t L = pick((master >> 8) & 3, sumL, c1L, c3L), R = pick((master >> 10) & 3, sumR, c1R, c3R);
    int mv = master & 0x7F;
    L = (L * mv) >> 7; R = (R * mv) >> 7;
    left = (int16_t)std::max(-32767, std::min(32767, L));
    right = (int16_t)std::max(-32767, std::min(32767, R));
}


void Spu::capCtrlWritten(uint32_t mask) {
    for (int w = 0; w < 2; w++) {
        if (!((mask >> (8 * w)) & 0xFF)) continue;
        Cap& c = cap_[w];
        uint8_t ctrl = io_[0x508 + w];
        if (!(ctrl & 0x80)) { c.running = false; continue; }
        // (re)start, as desmume ProbeCapture
        c.running = true;
        c.curDad = r32(0x110 + w * 8) & 0x07FFFFFC;
        uint32_t len = r16(0x114 + w * 8); if (len == 0) len = 1;
        c.maxDad = c.curDad + len * 4;
        c.acc = 0; c.fifoN = 0; c.fifoHead = 0;
    }
}

uint16_t Spu::capStatus() const { return (uint16_t)((cap_[0].running ? 0x0080 : 0) | (cap_[1].running ? 0x8000 : 0)); }

void Spu::stepCapture(int w, int32_t mixSample, const int32_t* chanOut) {
    Cap& c = cap_[w];
    if (!c.running) return;
    uint8_t ctrl = io_[0x508 + w];
    bool add = ctrl & 1, fromChan = ctrl & 2, oneShot = ctrl & 4, pcm8 = ctrl & 8;
    int32_t out;
    if (!fromChan) out = mixSample;                                        // left/right mixer
    else if (add) out = chanOut[2 * w] + chanOut[2 * w + 1];               // ch0+ch1 / ch2+ch3
    else out = chanOut[2 * w];
    out = std::max(-0x8000, std::min(0x7FFF, out));

    // The capture advances at the sample rate of its associated channel (1 for capture 0, 3 for capture 1)
    uint32_t period = 0x10000 - r16((uint32_t)(1 + 2 * w) * 16 + 8);
    if (period == 0) period = 1;
    c.acc += 512;
    uint32_t n = c.acc / period; c.acc %= period;
    while (n--) {
        // delay the stored sample by 16 so a reverb loop reading just behind the write pointer sees old data (desmume)
        if (c.fifoN < 16) { c.fifo[(c.fifoHead + c.fifoN) & 15] = out; c.fifoN++; continue; }
        int32_t sample = c.fifo[c.fifoHead];
        c.fifo[c.fifoHead] = out; c.fifoHead = (c.fifoHead + 1) & 15;
        if (pcm8) { bus_.write8(c.curDad, (uint32_t)(int8_t)(sample >> 8) & 0xFF); c.curDad += 1; }
        else { bus_.write16(c.curDad, (uint32_t)(int16_t)sample & 0xFFFF); c.curDad += 2; }
        if (c.curDad >= c.maxDad) {
            if (oneShot) { c.running = false; io_[0x508 + w] &= 0x7F; return; }
            c.curDad = r32(0x110 + w * 8) & 0x07FFFFFC;
        }
    }
}

} // namespace dsemu
