#include <cstdio>
#include "check.h"
void runCpuTests();
void runSystemTests();
void runGfxTests();
void runPeripheralTests();
void runGpu3dTests();
int main() {
    runCpuTests();
    runSystemTests();
    runGfxTests();
    runPeripheralTests();
    runGpu3dTests();
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
