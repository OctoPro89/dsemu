cmake_minimum_required(VERSION 3.16)
project(dsemu CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)   # an unoptimised emulator is unusably slow
endif()

add_library(dsemu_core STATIC
    core/src/rom.cpp
    core/src/arm_cpu.cpp
    core/src/nds_bus.cpp
    core/src/vram.cpp
    core/src/gpu2d.cpp
    core/src/gpu3d.cpp
    core/src/backup.cpp
    core/src/spi.cpp
    core/src/rtc.cpp
    core/src/spu.cpp
    core/src/system.cpp
    core/src/hle_bios.cpp
    core/src/emulator.cpp)
target_include_directories(dsemu_core PUBLIC core/include PRIVATE core/src)

add_executable(dsemu_tests tests/cpu_tests.cpp tests/system_tests.cpp tests/gfx_tests.cpp tests/periph_tests.cpp tests/gpu3d_tests.cpp tests/test_main.cpp)
target_link_libraries(dsemu_tests dsemu_core)
target_include_directories(dsemu_tests PRIVATE core/src)
enable_testing()
add_test(NAME cpu_tests COMMAND dsemu_tests)

add_executable(dsemu_gfxdemo tests/gfx_demo.cpp)      # renders a showcase scene to a PPM and reports speed
target_link_libraries(dsemu_gfxdemo dsemu_core)
target_include_directories(dsemu_gfxdemo PRIVATE core/src)

add_executable(dsemu_gfx3ddemo tests/gfx3d_demo.cpp)   # lit, textured, rotating cube -> PPM
target_link_libraries(dsemu_gfx3ddemo dsemu_core)
target_include_directories(dsemu_gfx3ddemo PRIVATE core/src)

add_executable(dsemu_headless frontends/headless/main.cpp)
target_link_libraries(dsemu_headless dsemu_core)

if(WIN32)
    add_executable(dsemu_win32 WIN32 frontends/win32/main.cpp)
    target_link_libraries(dsemu_win32 dsemu_core user32 gdi32 comdlg32 winmm)
endif()
