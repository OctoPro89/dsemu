// Headless frontend: prints ROM/CPU info, runs N frames, writes a PPM of both screens.
// Doubles as the integration-test harness; works on any OS with a C++17 compiler.
//   dsemu_headless [--bios9 f --bios7 f] [--save file.sav] [--savetype eeprom|flash|fram|none [--savesize N]]
//                  [--wav out.wav] [--diag] rom.nds [frames] [out.ppm]
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include "dsemu/emulator.h"

static bool readFile(const std::string& path, std::vector<uint8_t>& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    out.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return true;
}

int main(int argc, char** argv) {
    std::string bios9Path, bios7Path, savePath, saveType, wavPath;
    bool diag = false;
    size_t saveSize = 0;
    std::vector<std::string> pos;
    for (int i = 1; i < argc; i++) {
        if (!std::strcmp(argv[i], "--bios9") && i + 1 < argc) bios9Path = argv[++i];
        else if (!std::strcmp(argv[i], "--bios7") && i + 1 < argc) bios7Path = argv[++i];
        else if (!std::strcmp(argv[i], "--save") && i + 1 < argc) savePath = argv[++i];
        else if (!std::strcmp(argv[i], "--savetype") && i + 1 < argc) saveType = argv[++i];
        else if (!std::strcmp(argv[i], "--savesize") && i + 1 < argc) saveSize = (size_t)std::strtoull(argv[++i], nullptr, 0);
        else if (!std::strcmp(argv[i], "--wav") && i + 1 < argc) wavPath = argv[++i];
        else if (!std::strcmp(argv[i], "--diag")) diag = true;
        else pos.push_back(argv[i]);
    }
    if (pos.empty()) {
        std::fprintf(stderr, "usage: %s [--bios9 f --bios7 f] rom.nds [frames] [out.ppm]\n", argv[0]);
        return 1;
    }

    dsemu::Emulator emu;
    emu.setLogHandler([](const std::string& m) { std::fprintf(stderr, "[dsemu] %s\n", m.c_str()); });

    if (!bios9Path.empty() || !bios7Path.empty()) {
        std::vector<uint8_t> b9, b7;
        if (!readFile(bios9Path, b9) || !readFile(bios7Path, b7))
            std::fprintf(stderr, "could not read BIOS files; using built-in HLE BIOS\n");
        else if (!emu.setBios(std::move(b9), std::move(b7)))
            std::fprintf(stderr, "BIOS files have the wrong size (need 4096 and 16384 bytes); using built-in HLE BIOS\n");
    }

    if (!savePath.empty()) { std::vector<uint8_t> sav; if (readFile(savePath, sav)) emu.loadSave(std::move(sav)); }
    if (saveType == "eeprom") emu.setSaveType(dsemu::SaveKind::Eeprom, saveSize ? saveSize : 65536);
    else if (saveType == "flash") emu.setSaveType(dsemu::SaveKind::Flash, saveSize ? saveSize : 524288);
    else if (saveType == "fram") emu.setSaveType(dsemu::SaveKind::Fram, saveSize ? saveSize : 32768);
    else if (saveType == "none") emu.setSaveType(dsemu::SaveKind::None, 0);

    std::vector<uint8_t> rom;
    if (!readFile(pos[0], rom)) { std::fprintf(stderr, "cannot open %s\n", pos[0].c_str()); return 1; }
    auto err = emu.loadRom(std::move(rom));
    if (err != dsemu::RomError::None) { std::fprintf(stderr, "load failed: %s\n", dsemu::romErrorString(err)); return 1; }

    const auto& h = emu.header();
    std::printf("Title: %s  Code: %s  Maker: %s\n", h.title.c_str(), h.gameCode.c_str(), h.makerCode.c_str());
    std::printf("ARM9: rom=0x%X entry=0x%08X ram=0x%08X size=0x%X\n", h.arm9.romOffset, h.arm9.entry, h.arm9.ramAddress, h.arm9.size);
    std::printf("ARM7: rom=0x%X entry=0x%08X ram=0x%08X size=0x%X\n", h.arm7.romOffset, h.arm7.entry, h.arm7.ramAddress, h.arm7.size);
    std::printf("Header CRC: stored=0x%04X computed=0x%04X (%s)\n", h.headerCrcStored, h.headerCrcComputed,
                h.headerCrcStored == h.headerCrcComputed ? "ok" : "MISMATCH");
    std::printf("BIOS: %s\n", emu.usingRealBios() ? "real dump" : "built-in HLE");
    std::printf("Backup: %s\n", emu.saveDescription().c_str());

    int frames = pos.size() > 1 ? std::atoi(pos[1].c_str()) : 60;
    std::vector<int16_t> audio;
    for (int i = 0; i < frames; i++) {
        emu.runFrame();
        int16_t buf[4096 * 2]; size_t n;
        while ((n = emu.readAudio(buf, 4096)) > 0) if (!wavPath.empty()) audio.insert(audio.end(), buf, buf + n * 2);
    }

    if (diag) std::printf("\n%s", emu.diagnose().c_str());

    if (!wavPath.empty()) {   // 16-bit stereo PCM WAV
        std::ofstream w(wavPath, std::ios::binary);
        uint32_t rate = (uint32_t)(dsemu::Emulator::audioSampleRate() + 0.5), dataBytes = (uint32_t)(audio.size() * 2);
        auto u32 = [&](uint32_t v) { w.write(reinterpret_cast<const char*>(&v), 4); };
        auto u16 = [&](uint16_t v) { w.write(reinterpret_cast<const char*>(&v), 2); };
        w.write("RIFF", 4); u32(36 + dataBytes); w.write("WAVEfmt ", 8); u32(16); u16(1); u16(2); u32(rate); u32(rate * 4); u16(4); u16(16);
        w.write("data", 4); u32(dataBytes);
        w.write(reinterpret_cast<const char*>(audio.data()), dataBytes);
        std::printf("Audio: wrote %zu frames at %u Hz to %s\n", audio.size() / 2, rate, wavPath.c_str());
    }
    if (!savePath.empty() && emu.saveDirty()) {
        std::ofstream f(savePath, std::ios::binary);
        f.write(reinterpret_cast<const char*>(emu.saveData().data()), (std::streamsize)emu.saveData().size());
        std::printf("Save: wrote %zu bytes to %s\n", emu.saveData().size(), savePath.c_str());
    }

    for (int which : { 9, 7 }) {
        auto c = emu.debugCpu(which);
        std::printf("ARM%d: pc=%08X cpsr=%08X %s%s  r0=%08X r1=%08X r2=%08X r3=%08X sp=%08X lr=%08X\n", which, c.r[15], c.cpsr,
                    c.thumb ? "thumb" : "arm", c.halted ? " halted" : "", c.r[0], c.r[1], c.r[2], c.r[3], c.r[13], c.r[14]);
    }

    if (pos.size() > 2) {
        std::ofstream o(pos[2], std::ios::binary);
        o << "P6\n" << dsemu::kScreenW << " " << dsemu::kScreenH * 2 << "\n255\n";
        for (auto s : { dsemu::Screen::Top, dsemu::Screen::Bottom }) {
            const uint32_t* px = emu.framebuffer(s);
            for (int i = 0; i < dsemu::kScreenW * dsemu::kScreenH; i++) {
                char rgb[3] = { char(px[i] & 255), char((px[i] >> 8) & 255), char((px[i] >> 16) & 255) };
                o.write(rgb, 3);
            }
        }
    }
    return 0;
}
