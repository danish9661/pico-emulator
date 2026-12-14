cmake_minimum_required(VERSION 3.10)
project(Pico-emu
    VERSION 1.0.4
    DESCRIPTION "A lightweight RP2040/RP2350 emulator in C"
    LANGUAGES C
)

# C Standard
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

# Default to an optimized build: a bare `cmake -S . -B build` used to
# configure with no build type (-O0), which made instruction-bound guests
# (WiFi join, W6300 QSPI DHCP) look "stalled" while they were merely
# ~5-10x slower. build.sh already passes Release; this makes the direct
# CMake path match it. `-DCMAKE_BUILD_TYPE=Debug` still works.
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra -pedantic -g -Wno-stringop-overflow")

# ========================================================================
# Optional Features
# ========================================================================

option(ENABLE_FUSE "Enable FUSE filesystem mount support (requires libfuse3)" OFF)
option(ENABLE_CAPSTONE "Cross-check decode against libcapstone when present (runtime .so + headers)" ON)
option(ENABLE_TUI "Native ncurses TUI debugger (--tui)" ON)

# Include directories
include_directories(include include/rp2040 include/rp2350_rv include/rp2350_arm)

# ========================================================================
# Source files (shared between all targets)
# ========================================================================

set(EMU_SOURCES
    src/cpu.c
    src/instructions.c
    src/thumb32.c
    src/membus.c
    src/uf2.c
    src/elf.c
    src/gpio.c
    src/timer.c
    src/nvic.c
    src/clocks.c
    src/adc.c
    src/rom.c
    src/uart.c
    src/spi.c
    src/i2c.c
    src/pwm.c
    src/dma.c
    src/pio.c
    src/gdb.c
    src/usb.c
    src/rtc.c
    src/netbridge.c
    src/wire.c
    src/storage.c
    src/sdcard.c
    src/emmc.c
    src/fatfs.c
    src/fuse_mount.c
    src/w5500.c
    src/w6300.c
    src/enc28j60.c
    src/bme280.c
    src/corepool.c
    src/cyw43.c
    src/tapif.c
    src/devtools.c
    src/vnet.c
    src/sdd.c
    src/sdd_thermo.c
    src/sdd_eeprom.c
    src/sdd_jsmirror.c
    src/i2c_bitbang.c
    src/sdd_spimirror.c
    src/rp2350_rv/rv_cpu.c
    src/rp2350_rv/rv_clint.c
    src/rp2350_rv/rv_membus.c
    src/rp2350_rv/rv_bootrom.c
    src/rp2350_rv/rp2350_periph.c
    src/rp2350_rv/picobin.c
    src/rp2350_arm/m33_cpu.c
    src/savestate.c
    src/harness.c
    src/sdd_secelem.c
    src/dwarf_src.c
    src/tui.c
    src/secureboot.c
    src/qspidev.c
    src/usbdev.c
    src/swd.c
)

# ========================================================================
# FUSE support (auto-detect or explicit)
# ========================================================================

if(ENABLE_FUSE)
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(FUSE3 REQUIRED fuse3)
    add_compile_definitions(ENABLE_FUSE)
    include_directories(${FUSE3_INCLUDE_DIRS})
    set(FUSE_LIBS ${FUSE3_LIBRARIES})
    message(STATUS "FUSE support: enabled (${FUSE3_VERSION})")
else()
    set(FUSE_LIBS "")
    message(STATUS "FUSE support: disabled (use -DENABLE_FUSE=ON to enable)")
endif()

# Optional libcapstone (--capstone decode cross-check). Auto-detected:
# needs both the header and the library; absent either, the flag stays
# accepted but reports "not compiled in" at runtime. Detection also
# accepts a versioned runtime library without a -dev symlink (e.g.
# /lib64/libcapstone.so.5) and headers bundled with the python
# capstone wheel (declarations only, same C API) linked against the
# system library. Nothing is vendored. Excluded for Emscripten.
set(CAPSTONE_LIBS "")
set(CAPSTONE_SUMMARY "disabled")
if(ENABLE_CAPSTONE AND NOT EMSCRIPTEN)
    find_path(CAPSTONE_INCLUDE_DIR NAMES capstone/capstone.h)
    find_library(CAPSTONE_LIBRARY NAMES capstone)
    if(NOT CAPSTONE_LIBRARY)
        find_file(CAPSTONE_LIBRARY_FILE
            NAMES libcapstone.so.5 libcapstone.so.6 libcapstone.so.4 libcapstone.so
            PATHS /lib64 /usr/lib64 /usr/lib/x86_64-linux-gnu /usr/lib /usr/local/lib)
        if(CAPSTONE_LIBRARY_FILE)
            set(CAPSTONE_LIBRARY ${CAPSTONE_LIBRARY_FILE})
        endif()
    endif()
    if(NOT CAPSTONE_INCLUDE_DIR)
        file(GLOB _cap_py_inc "$ENV{HOME}/.local/lib/python*/site-packages/capstone/include")
        foreach(_cap_d IN LISTS _cap_py_inc)
            if(EXISTS "${_cap_d}/capstone/capstone.h")
                set(CAPSTONE_INCLUDE_DIR ${_cap_d})
                break()
            endif()
        endforeach()
    endif()
    if(NOT CAPSTONE_LIBRARY)
        file(GLOB _cap_py_lib "$ENV{HOME}/.local/lib/python*/site-packages/capstone/lib")
        foreach(_cap_d IN LISTS _cap_py_lib)
            if(EXISTS "${_cap_d}/libcapstone.so")
                set(CAPSTONE_LIBRARY "${_cap_d}/libcapstone.so")
                break()
            endif()
        endforeach()
    endif()
    if(CAPSTONE_INCLUDE_DIR AND CAPSTONE_LIBRARY)
        add_compile_definitions(HAVE_CAPSTONE)
        set(CAPSTONE_LIBS ${CAPSTONE_LIBRARY})
        include_directories(${CAPSTONE_INCLUDE_DIR})
        set(CAPSTONE_SUMMARY "enabled (${CAPSTONE_LIBRARY}, ${CAPSTONE_INCLUDE_DIR})")
        message(STATUS "Capstone: enabled (${CAPSTONE_LIBRARY}, headers: ${CAPSTONE_INCLUDE_DIR})")
    else()
        set(CAPSTONE_SUMMARY "NOT found -- --capstone reports not-compiled-in")
        message(STATUS "Capstone: NOT found (headers/library) -- --capstone reports not-compiled-in")
    endif()
else()
    message(STATUS "Capstone: disabled (ENABLE_CAPSTONE=OFF or Emscripten build)")
endif()

# Optional ncurses TUI (--tui, native only; src/tui.c self-guards).
set(TUI_LIBS "")
if(ENABLE_TUI)
    find_path(NCURSES_INCLUDE_DIR ncurses.h)
    find_library(NCURSES_LIBRARY ncurses)
    if(NCURSES_INCLUDE_DIR AND NCURSES_LIBRARY)
        add_compile_definitions(HAVE_NCURSES)
        set(TUI_LIBS ${NCURSES_LIBRARY})
        include_directories(${NCURSES_INCLUDE_DIR})
        message(STATUS "TUI: ncurses enabled (${NCURSES_LIBRARY})")
    else()
        message(STATUS "TUI: ncurses NOT found -- --tui reports not-compiled-in")
    endif()
endif()

# Common link libraries
set(COMMON_LIBS m pthread ${FUSE_LIBS} ${CAPSTONE_LIBS} ${TUI_LIBS})

# ========================================================================
# Targets
# ========================================================================

# Main executable
add_executable(picoemu src/main.c ${EMU_SOURCES})
target_link_libraries(picoemu ${COMMON_LIBS})
add_custom_command(TARGET picoemu POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:picoemu> ${CMAKE_SOURCE_DIR}/picoemu
    COMMENT "Copying picoemu to project root"
)

# Test executable
enable_testing()
add_executable(picoemu_tests tests/test_suite.c ${EMU_SOURCES})
target_link_libraries(picoemu_tests ${COMMON_LIBS})
add_test(NAME picoemu_tests COMMAND picoemu_tests)

# Benchmark executable
add_executable(picoemu_bench tests/benchmark.c ${EMU_SOURCES})
target_link_libraries(picoemu_bench ${COMMON_LIBS})

# Install target
install(TARGETS picoemu DESTINATION bin)

# ========================================================================
# Build summary
# ========================================================================

message(STATUS "")
message(STATUS "Pico-emu RP2040 Emulator v${PROJECT_VERSION}")
message(STATUS "  Build type:    ${CMAKE_BUILD_TYPE}")
message(STATUS "  FUSE mount:    ${ENABLE_FUSE}")
message(STATUS "  Capstone:      ${CAPSTONE_SUMMARY}")
message(STATUS "  C compiler:    ${CMAKE_C_COMPILER}")
message(STATUS "")
