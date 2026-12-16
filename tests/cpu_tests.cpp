// CPU + bus unit tests. Programs are hand-assembled (no toolchain dependency).
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <vector>
#include "arm_cpu.h"
#include "nds_bus.h"
#include "system.h"
#include "check.h"

using namespace dsemu;

// 64 KB flat RAM, no vectors remapping.
struct FlatBus : IBus {
    std::vector<uint8_t> ram = std::vector<uint8_t>(0x10000);
    template <class T> T rd(uint32_t a) { T v{}; a &= 0xFFFF; std::memcpy(&v, &ram[a & ~(sizeof(T) - 1)], sizeof(T)); return v; }
    template <class T> void wr(uint32_t a, uint32_t v) { a &= 0xFFFF; T t = (T)v; std::memcpy(&ram[a & ~(sizeof(T) - 1)], &t, sizeof(T)); }
    uint32_t read8(uint32_t a) override { return rd<uint8_t>(a); }
    uint32_t read16(uint32_t a) override { return rd<uint16_t>(a); }
    uint32_t read32(uint32_t a) override { return rd<uint32_t>(a); }
    void write8(uint32_t a, uint32_t v) override { wr<uint8_t>(a, v); }
    void write16(uint32_t a, uint32_t v) override { wr<uint16_t>(a, v); }
    void write32(uint32_t a, uint32_t v) override { wr<uint32_t>(a, v); }
    void putArm(uint32_t a, std::initializer_list<uint32_t> w) { for (auto x : w) { write32(a, x); a += 4; } }
    void putThumb(uint32_t a, std::initializer_list<uint16_t> w) { for (auto x : w) { write16(a, x); a += 2; } }
};

struct Rig {
    FlatBus bus;
    ArmCpu cpu;
    explicit Rig(ArmCpu::Arch a) : cpu(a, bus) { cpu.reset(0x100); cpu.setCpsr(0x1F); }  // SYS mode, IRQs enabled
    void run(int n) { for (int i = 0; i < n; i++) cpu.step(); }
    void runUntil(uint32_t pc, int max = 10000) { for (int i = 0; i < max && cpu.pc() != pc; i++) cpu.step(); }
};

static void testArmBasics() {
    Rig t(ArmCpu::Arch::ARMv4T);
    t.bus.putArm(0x100, { 0xE3A00005, 0xE3A01007, 0xE0802001, 0xE0503001 });  // MOV,MOV,ADD r2=r0+r1, SUBS r3=r0-r1
    t.run(4);
    CHECK_EQ(t.cpu.r[2], 12);
    CHECK_EQ(t.cpu.r[3], 0xFFFFFFFE);
    CHECK(t.cpu.cpsrValue() & ArmCpu::kN);
    CHECK(!(t.cpu.cpsrValue() & ArmCpu::kC));  // borrow => C clear

    // sum 1..10 loop with BNE
    Rig l(ArmCpu::Arch::ARMv4T);
    l.bus.putArm(0x100, { 0xE3A00000, 0xE3A0100A, 0xE0800001, 0xE2511001, 0x1AFFFFFC });
    l.runUntil(0x114);
    CHECK_EQ(l.cpu.r[0], 55);

    // shifts: MOV r1,r0,LSL #4
    Rig s(ArmCpu::Arch::ARMv4T);
    s.bus.putArm(0x100, { 0xE3A00001, 0xE1A01200 });
    s.run(2);
    CHECK_EQ(s.cpu.r[1], 16);

    // overflow: 0x7FFFFFFF + 1 sets V and N
    Rig o(ArmCpu::Arch::ARMv4T);
    o.bus.putArm(0x100, { 0xE3E00102, 0xE3A01001, 0xE0900001 /*ADDS r0,r0,r1*/ , 0xE0910001 });
    o.run(3);
    CHECK_EQ(o.cpu.r[0], 0x80000000);
    CHECK(o.cpu.cpsrValue() & ArmCpu::kV);
    CHECK(o.cpu.cpsrValue() & ArmCpu::kN);
}

static void testMemoryOps() {
    Rig t(ArmCpu::Arch::ARMv4T);
    t.bus.putArm(0x100, { 0xE3A00B01, 0xE3A010AB, 0xE5801000, 0xE5902000, 0xE5D03000, 0xE5904001 });  // data at 0x400
    t.run(6);
    CHECK_EQ(t.bus.read32(0x400), 0xAB);
    CHECK_EQ(t.cpu.r[0], 0x400);
    CHECK_EQ(t.cpu.r[2], 0xAB);
    CHECK_EQ(t.cpu.r[3], 0xAB);
    CHECK_EQ(t.cpu.r[4], 0xAB000000);  // unaligned LDR rotates

    // STMIA / LDMDB
    Rig m(ArmCpu::Arch::ARMv4T);
    m.bus.putArm(0x100, { 0xE3A00C02, 0xE3A01001, 0xE3A02002, 0xE3A03003, 0xE8A0000E, 0xE9300070 });
    m.run(5);
    CHECK_EQ(m.bus.read32(0x200), 1);
    CHECK_EQ(m.bus.read32(0x204), 2);
    CHECK_EQ(m.bus.read32(0x208), 3);
    CHECK_EQ(m.cpu.r[0], 0x20C);
    m.run(1);
    CHECK_EQ(m.cpu.r[4], 1); CHECK_EQ(m.cpu.r[5], 2); CHECK_EQ(m.cpu.r[6], 3);
    CHECK_EQ(m.cpu.r[0], 0x200);

    // MUL
    Rig u(ArmCpu::Arch::ARMv4T);
    u.bus.putArm(0x100, { 0xE3A00006, 0xE3A01007, 0xE0020190 });
    u.run(3);
    CHECK_EQ(u.cpu.r[2], 42);
}

static void testInterworkingAndThumb() {
    Rig t(ArmCpu::Arch::ARMv4T);
    t.bus.putArm(0x100, { 0xE3A00C02, 0xE3800001, 0xE12FFF10 });  // r0=0x201; BX r0
    t.bus.putThumb(0x200, { 0x202A, 0x2108, 0x1842, 0x0093, 0xE7FE });  // MOVS r0,#42; MOVS r1,#8; ADDS r2,r0,r1; LSLS r3,r2,#2; B .
    t.run(3);
    CHECK(t.cpu.thumb());
    t.run(4);
    CHECK_EQ(t.cpu.r[2], 50);
    CHECK_EQ(t.cpu.r[3], 200);

    // Thumb loop: sum 1..10
    Rig l(ArmCpu::Arch::ARMv4T);
    l.cpu.setCpsr(0x3F);  // SYS + T
    l.cpu.reset(0x100); l.cpu.setCpsr(0x3F); l.cpu.r[15] = 0x100 + 4;
    l.bus.putThumb(0x100, { 0x2000, 0x210A, 0x1840, 0x3901, 0xD1FC, 0xE7FE });
    l.runUntil(0x10A);
    CHECK_EQ(l.cpu.r[0], 55);

    // Thumb BL / BX LR
    Rig b(ArmCpu::Arch::ARMv4T);
    b.cpu.reset(0x100); b.cpu.setCpsr(0x3F); b.cpu.r[15] = 0x100 + 4;
    b.bus.putThumb(0x100, { 0xF000, 0xF808, 0x2601, 0xE7FE });
    b.bus.putThumb(0x114, { 0x2509, 0x4770 });
    b.run(6);
    CHECK_EQ(b.cpu.r[5], 9);
    CHECK_EQ(b.cpu.r[6], 1);
}

static void testExceptions() {
    Rig t(ArmCpu::Arch::ARMv4T);
    t.bus.putArm(0x08, { 0xE1B0F00E });                                  // vector: MOVS pc,lr
    t.bus.putArm(0x100, { 0xE3A00001, 0xEF000000, 0xE3A01002, 0xEAFFFFFE });
    t.run(3);
    CHECK_EQ(t.cpu.cpsrValue() & 0x1F, 0x1F);   // back in SYS after return
    t.run(1);
    CHECK_EQ(t.cpu.r[0], 1);
    CHECK_EQ(t.cpu.r[1], 2);

    // IRQ entry + return with SUBS pc,lr,#4
    Rig q(ArmCpu::Arch::ARMv4T);
    q.bus.putArm(0x18, { 0xE25EF004 });
    q.bus.putArm(0x100, { 0xE3A00001, 0xE3A01002, 0xEAFFFFFE });
    q.run(1);
    q.cpu.irqLine = true;
    q.cpu.step();   // takes IRQ, executes first vector instruction (return)
    q.cpu.irqLine = false;
    CHECK_EQ(q.cpu.cpsrValue() & 0x1F, 0x1F);
    q.run(1);
    CHECK_EQ(q.cpu.r[1], 2);   // execution resumed at the interrupted instruction
}

static void testPsr() {
    Rig t(ArmCpu::Arch::ARMv4T);
    t.bus.putArm(0x100, { 0xE328F20F, 0xE10F0000 });  // MSR cpsr_f,#0xF0000000 ; MRS r0,cpsr
    t.run(2);
    CHECK_EQ(t.cpu.r[0] >> 28, 0xF);
    CHECK_EQ(t.cpu.r[0] & 0x1F, 0x1F);
}

static void testV5Extras() {
    Rig t(ArmCpu::Arch::ARMv5TE);
    t.bus.putArm(0x100, { 0xE3A00801, 0xE16F1F10 });   // MOV r0,#0x10000 ; CLZ r1,r0
    t.run(2);
    CHECK_EQ(t.cpu.r[1], 15);

    Rig q(ArmCpu::Arch::ARMv5TE);
    q.bus.putArm(0x100, { 0xE3E00102, 0xE3A01001, 0xE1012050 });  // QADD r2,r0,r1 saturates
    q.run(3);
    CHECK_EQ(q.cpu.r[2], 0x7FFFFFFF);
    CHECK(q.cpu.cpsrValue() & ArmCpu::kQ);

    Rig m(ArmCpu::Arch::ARMv5TE);
    m.bus.putArm(0x100, { 0xE3E00000 /*r0=0xFFFFFFFF*/, 0xE3A01005, 0xE1620180 /*SMULBB r2,r0,r1*/ });
    m.run(3);
    CHECK_EQ(m.cpu.r[2], (uint32_t)-5);

    // BLX register -> Thumb, ARMv4 must reject it as undefined
    Rig x(ArmCpu::Arch::ARMv5TE);
    x.bus.putArm(0x100, { 0xE3A00C02, 0xE3800001, 0xE12FFF30 });  // r0=0x201; BLX r0
    x.run(3);
    CHECK(x.cpu.thumb());
    CHECK_EQ(x.cpu.r[14], 0x10C);

    // ARMv4 treats NV-condition space as never-execute; v5 BLX immediate switches to Thumb
    Rig y(ArmCpu::Arch::ARMv5TE);
    y.bus.putArm(0x100, { 0xFA000010 });  // BLX +0x40 => 0x100+8+0x40 = 0x148
    y.run(1);
    CHECK(y.cpu.thumb());
    CHECK_EQ(y.cpu.pc(), 0x148);
    CHECK_EQ(y.cpu.r[14], 0x104);

    // LDRD / STRD
    Rig d(ArmCpu::Arch::ARMv5TE);
    d.bus.putArm(0x100, { 0xE3A00C02, 0xE3A02011, 0xE3A03022, 0xE1C020F0 /*STRD r2,[r0]*/, 0xE1C040D0 /*LDRD r4,[r0]*/ });
    d.run(5);
    CHECK_EQ(d.cpu.r[4], 0x11); CHECK_EQ(d.cpu.r[5], 0x22);
}


static void testEdgeCases() {
    // 64-bit add via ADDS/ADC
    Rig a(ArmCpu::Arch::ARMv4T);
    a.bus.putArm(0x100, { 0xE3E00000 /*r0=-1*/, 0xE3A01001, 0xE0902001 /*ADDS r2,r0,r1*/, 0xE0A43005 /*ADC r3,r4,r5*/ });
    a.run(4);
    CHECK_EQ(a.cpu.r[2], 0);
    CHECK_EQ(a.cpu.r[3], 1);

    // Shifter edge cases: LSR by 32 (reg), ASR #32 (imm 0), RRX
    Rig s(ArmCpu::Arch::ARMv4T);
    s.bus.putArm(0x100, { 0xE3A00102 /*r0=0x80000000*/, 0xE3A01020 /*r1=32*/, 0xE1B02130 /*MOVS r2,r0,LSR r1*/ });
    s.run(3);
    CHECK_EQ(s.cpu.r[2], 0);
    CHECK(s.cpu.cpsrValue() & ArmCpu::kC);
    CHECK(s.cpu.cpsrValue() & ArmCpu::kZ);
    Rig s2(ArmCpu::Arch::ARMv4T);
    s2.bus.putArm(0x100, { 0xE3A00102, 0xE1B02040 /*MOVS r2,r0,ASR #32*/ });
    s2.run(2);
    CHECK_EQ(s2.cpu.r[2], 0xFFFFFFFF);
    CHECK(s2.cpu.cpsrValue() & ArmCpu::kC);
    Rig s3(ArmCpu::Arch::ARMv4T);
    s3.bus.putArm(0x100, { 0xE3A00102, 0xE3A01001, 0xE0511001 /*SUBS r1,r1,r1 -> C=1*/, 0xE1B02060 /*MOVS r2,r0,RRX*/ });
    s3.run(4);
    CHECK_EQ(s3.cpu.r[2], 0xC0000000);

    // Halfword / signed loads
    Rig h(ArmCpu::Arch::ARMv4T);
    h.bus.write32(0x400, 0x8000FFFE);
    h.bus.putArm(0x100, { 0xE3A00B01 /*r0=0x400*/, 0xE1D020B2 /*LDRH r2,[r0,#2]*/, 0xE1D030F2 /*LDRSH r3,[r0,#2]*/, 0xE1D040D0 /*LDRSB r4,[r0]*/ });
    h.run(4);
    CHECK_EQ(h.cpu.r[2], 0x8000);
    CHECK_EQ(h.cpu.r[3], 0xFFFF8000);
    CHECK_EQ(h.cpu.r[4], 0xFFFFFFFE);

    // Long multiplies
    Rig m(ArmCpu::Arch::ARMv4T);
    m.bus.putArm(0x100, { 0xE3E00000 /*r0=-1*/, 0xE3A01002 /*r1=2*/, 0xE0832190 /*UMULL r2,r3,r0,r1*/, 0xE0C65190 /*SMULL r5,r6,r0,r1*/ });
    m.run(4);
    CHECK_EQ(m.cpu.r[2], 0xFFFFFFFE); CHECK_EQ(m.cpu.r[3], 1);
    CHECK_EQ(m.cpu.r[5], 0xFFFFFFFE); CHECK_EQ(m.cpu.r[6], 0xFFFFFFFF);

    // SWP
    Rig w(ArmCpu::Arch::ARMv4T);
    w.bus.write32(0x400, 0x11111111);
    w.bus.putArm(0x100, { 0xE3A01B01, 0xE3A00055, 0xE1012090 /*SWP r2,r0,[r1]*/ });
    w.run(3);
    CHECK_EQ(w.cpu.r[2], 0x11111111);
    CHECK_EQ(w.bus.read32(0x400), 0x55);

    // Thumb PUSH {r0,r1,lr} / POP {r0,r1,pc}
    Rig t(ArmCpu::Arch::ARMv4T);
    t.cpu.reset(0x100); t.cpu.setCpsr(0x3F); t.cpu.r[15] = 0x104;
    t.cpu.r[13] = 0x800; t.cpu.r[0] = 0xAA; t.cpu.r[1] = 0xBB; t.cpu.r[14] = 0x201;
    t.bus.putThumb(0x100, { 0xB503, 0x2000, 0x2100, 0xBD03 });
    t.run(4);
    CHECK_EQ(t.cpu.r[0], 0xAA); CHECK_EQ(t.cpu.r[1], 0xBB);
    CHECK_EQ(t.cpu.r[13], 0x800);
    CHECK_EQ(t.cpu.pc(), 0x200);
}

static void testBusAndCp15() {
    NdsSystem sys;
    Arm9Bus& b9 = sys.bus9;
    Arm7Bus& b7 = sys.bus7;
    ArmCpu& cpu9 = sys.cpu9;
    b9.setupDirectBoot();

    // CP15 main ID via MRC p15,0,r0,c0,c0,0
    cpu9.reset(0x02000000);
    b9.write32(0x02000000, 0xEE100F10);
    cpu9.step();
    CHECK_EQ(cpu9.r[0], 0x41059461);

    // ITCM / DTCM / main RAM
    b9.write32(0x00000010, 0xDEADBEEF);
    CHECK_EQ(b9.read32(0x00000010), 0xDEADBEEF);
    CHECK_EQ(b9.read32(0x00008010), 0xDEADBEEF);   // ITCM mirrors every 32 KB
    b9.write32(0x027C0000, 0x12345678);
    CHECK_EQ(b9.read32(0x027C0000), 0x12345678);
    CHECK_EQ(b9.read32(0x027C4000), 0);              // just past the 16 KB DTCM: plain main RAM
    b9.cp15Write(9, 1, 0, 0x027C0012);               // grow DTCM region to 256 KB; 16 KB of storage mirrors across it
    CHECK_EQ(b9.read32(0x027C4000), 0x12345678);
    b9.cp15Write(9, 1, 0, 0x027C000A);               // restore
    b9.write16(0x02001002, 0xBEEF);
    CHECK_EQ(b9.read32(0x02001000), 0xBEEF0000);
    CHECK_EQ(b7.read32(0x02001000), 0xBEEF0000);    // main RAM is shared

    // Shared WRAM banking via WRAMCNT (ARM9-controlled)
    b9.write8(0x04000247, 3);                        // all 32 KB to ARM7
    b7.write32(0x03000000, 0xCAFEF00D);
    CHECK_EQ(b9.read32(0x03000000), 0);              // ARM9 sees nothing
    b9.write8(0x04000247, 0);                        // all 32 KB to ARM9
    CHECK_EQ(b9.read32(0x03000000), 0xCAFEF00D);     // same physical shared WRAM, now owned by ARM9
    b9.write8(0x04000247, 0);
    b7.write32(0x03000010, 0x55AA55AA);              // WRAMCNT=0: ARM7 sees its private 64 KB at 0x03000000
    CHECK_EQ(b7.read32(0x03800010), 0x55AA55AA);
    CHECK_EQ(b9.read32(0x03000010), 0);              // ...so ARM9's shared WRAM is untouched
    b9.write32(0x03000004, 0x0BADF00D);
    b9.write8(0x04000247, 3);
    CHECK_EQ(b7.read32(0x03000004), 0x0BADF00D);     // now visible to ARM7
    b9.write8(0x04000247, 1);                        // ARM7 gets first 16 KB, ARM9 gets second 16 KB
    CHECK_EQ(b7.read32(0x03000004), 0x0BADF00D);
    b7.write32(0x03800000, 0x77);                    // ARM7-private WRAM
    CHECK_EQ(b7.read32(0x03800000), 0x77);
    CHECK_EQ(b7.read32(0x03810000), 0x77);           // 64 KB mirror
}

void runCpuTests() {
    testArmBasics();
    testMemoryOps();
    testInterworkingAndThumb();
    testExceptions();
    testPsr();
    testV5Extras();
    testEdgeCases();
    testBusAndCp15();
}
