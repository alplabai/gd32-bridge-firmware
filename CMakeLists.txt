# SPDX-License-Identifier: Apache-2.0
#
# gd32-bridge firmware top-level CMake.
#
# Builds the Cortex-M33 firmware for the GD32G553MEY7TR on E1M-X V2N.
# This is a SEPARATE COMPILE ARTIFACT from the Zephyr-side alp-sdk
# library; the Zephyr build never descends here.  Invoke directly:
#
#   cmake -B build -DCMAKE_TOOLCHAIN_FILE=toolchain/arm-none-eabi.cmake
#   cmake --build build
#
# Every target links to build/<target>.elf (CMAKE_EXECUTABLE_SUFFIX, set
# directly below project()).  The default BRIDGE_HAL_BACKEND=stub
# build stops there -- the stub backend links no vendor Reset_Handler, so
# there is nothing for objcopy to extract into .hex/.bin.  Add
# -DBRIDGE_HAL_BACKEND=gd32 (and -DGD32_VENDOR_DIR=<path>, see below) for
# the flashable set: build/gd32-bridge.elf + .hex + .bin.
#
# Status: both backends build clean (arm-none-eabi-gcc 13.x).  The gd32
# backend links the GigaDevice firmware-library wrapper selected by
# GD32_VENDOR_DIR (or the pre-split fallback documented below) and drives
# the peripheral HAL plus the SPI1 + I2C0 slave transports.  Unsupported
# hardware-specific options return STATUS_NOSUPPORT; OTA opcodes are inert
# unless the partitioned build is selected with BRIDGE_OTA_PARTITIONED=ON.

cmake_minimum_required(VERSION 3.20)
project(gd32-bridge LANGUAGES C ASM)

# Every add_executable() target links to <name>.elf rather than the bare
# <name> a Generic-system build otherwise produces, so the artifacts carry
# the names this file's header and README.md document (#27 D9).
#
# This has to sit AFTER project(), not in toolchain/arm-none-eabi.cmake:
# CMake re-establishes the per-language executable suffix while processing
# project(), so a value set in the toolchain file is discarded and the
# targets still link to the bare name.
set(CMAKE_EXECUTABLE_SUFFIX ".elf")

# ----------------------------------------------------------------- #
# Backend selection                                                  #
# ----------------------------------------------------------------- #

# BRIDGE_HAL_BACKEND controls which bridge_hw_* implementation is
# linked.  Two modes:
#   * stub      -- builds against hal/bridge_hw_stub.c only; every
#                  HW-touching opcode reports BRIDGE_HW_ERR_NOTIMPL.
#                  Useful for protocol round-trip testing in
#                  hardware-less unit-test environments.
#   * gd32      -- builds against hal/bridge_hw_gd32.c +
#                  hal/transport_hw_gd32.c; requires the GigaDevice
#                  firmware library fetched by
#                  tools/fetch_gd32_library.sh.
set(BRIDGE_HAL_BACKEND "stub" CACHE STRING "Bridge HAL backend (stub | gd32)")

# ----------------------------------------------------------------- #
# Source layout                                                      #
# ----------------------------------------------------------------- #

set(GD32_BRIDGE_SOURCES
    src/main.c
    src/protocol.c
    src/boot_config.c
    src/transport_spi.c
    src/transport_i2c.c
    src/bootloader/bootloader.c
    src/ota.c
    src/crc32.c
)

# OTA self-flashing is gated: only -DBRIDGE_OTA_PARTITIONED=ON (paired with
# the partitioned bootloader layout + slot-linked app) arms the destructive
# flash path.  Default OFF -> ota_dispatch() returns STATUS_NOSUPPORT and the
# full-flash image can't brick itself.  A->B update + rollback was validated
# on silicon 2026-06-04; a fresh B->A update remains untested and HIL-gated.
option(BRIDGE_OTA_PARTITIONED "Arm the OTA Path-A flash path (HIL-gated)" OFF)

# Skip the end-of-transaction SPI1 peripheral reset (~28 us) when SPI_STAT shows no
# stale TX/RX state; otherwise the full reset runs as before (gh#165).  Counters:
# `bridge_spi_reinit_stats` over SWD.  Default OFF: the always-reset behaviour, the silicon-validated one.
option(BRIDGE_SPI_FAST_REINIT "Skip SPI reset at CS rising when SPI_STAT proves it idle (bench-unvalidated)" OFF)

# Opt-in DWT cycle-counter stats (issues #104, #353): per SPI transaction,
# cycles for request CRC / protocol_dispatch / reply stage / CS-edge to
# reply-staged; and on the gd32 backend, cycles per sample for one ADC DSP pump
# batch (adc_pump_sample) and one READ2 copy loop (adc_read2_sample).  All in
# the RAM struct `bridge_timing_stats` (layout: docs/timing-stats.md).  OFF adds
# no code and no data to the image.
# System clock: the part boots on the IRC8M 216 MHz PLL.  With HXTAL compiled
# in (default) it can move to an external clock on OSCIN (5L35023B SE2, HXTAL
# bypass) when the host asks (bridge_clock_try_hxtal(), hal/gd32/clock_hw.c),
# after a time-bounded start, an HXTAL/32 frequency check against the supported
# references, and an IRC8M fallback.  OFF selects the IRC8M-only build.
option(BRIDGE_CLOCK_HXTAL "Allow switching to the external clock on OSCIN (HXTAL bypass)" ON)
# Attempt that switch autonomously at boot instead of waiting for the host.
# Default OFF: on current units SE2 only reaches its final frequency when
# U-Boot configures the clock generator, AFTER the GD32 has booted, so an
# early lock could be followed by a frequency change the monitor cannot see.
option(BRIDGE_CLOCK_HXTAL_AT_BOOT "Attempt the HXTAL switch at boot (SE2 correct from POR only)" OFF)

option(BRIDGE_I2CM_INTERNAL_PULLUP "Bench-only: internal ~40k pull-up on I2C3 PC8/PC9 (production needs external pull-ups)" OFF)
option(BRIDGE_TIMING_STATS "Record SPI round-trip and ADC pump/READ2 per-sample DWT cycle stats in RAM (bench only)" OFF)
if(BRIDGE_TIMING_STATS)
    list(APPEND GD32_BRIDGE_SOURCES src/timing_stats.c)
endif()

if(BRIDGE_HAL_BACKEND STREQUAL "stub")
    list(APPEND GD32_BRIDGE_SOURCES hal/bridge_hw_stub.c)
elseif(BRIDGE_HAL_BACKEND STREQUAL "gd32")
    # hal/gd32/: the real peripheral hooks, split move-only into per-
    # peripheral translation units (fw v0.2.8 refactor).  init.c owns boot
    # bring-up + board-level reads; the rest are one TU per peripheral and
    # share tables/helpers via hal/gd32/gd32_common.h.
    # gd32_libc_stubs.c: weak `_init` / `_fini` newlib stubs needed
    # because `-nostartfiles` drops crti.o.  Only relevant to this
    # backend; the stub HAL backend never links the vendor Reset_Handler
    # that pulls in `__libc_init_array`.
    list(APPEND GD32_BRIDGE_SOURCES
        hal/gd32/reset_reason.c
        hal/gd32/init.c
        hal/gd32/adc.c
        hal/gd32/adc_dsp_chain.c
        hal/gd32/adc_stream.c
        hal/gd32/adc_stream2.c
        hal/gd32/counter.c
        hal/gd32/dac.c
        hal/gd32/clock_hw.c
        hal/gd32/clock_source.c
        hal/gd32/fault_diag.c
        hal/gd32/fault_handlers.c
        hal/gd32/gpio.c
        hal/gd32/i2c_event_priority.c
        hal/gd32/i2c_timeout.c
        hal/gd32/i2cm.c
        hal/gd32/i2cm_core.c
        hal/gd32/power.c
        hal/gd32/pwm.c
        hal/gd32/pwm_set.c
        hal/gd32/pwm_capture.c
        hal/gd32/pwm_preload_transaction.c
        hal/gd32/qenc.c
        hal/gd32/se_reset.c
        hal/gd32/spi_dma_arm_status.c
        hal/gd32/timer_sync.c
        hal/gd32/timer_sync_iti.c
        hal/gd32/timer_sync_master.c
        hal/gd32/tmu.c
        hal/gd32/tmu_q31_scale.c
        hal/gd32/trng.c
        hal/gd32/vref.c
        hal/transport_hw_gd32.c
        hal/fmc_ota.c
        hal/gd32_libc_stubs.c
    )
    # adc_stream.c only: -fno-math-errno lets the FFT magnitude's
    # __builtin_sqrtf compile to an inline vsqrt.f32 instead of a call to
    # newlib's sqrtf, which -Os keeps so that a negative argument could set
    # errno.  Nothing in this firmware reads errno, and the argument is
    # re*re + im*im, never negative.  The flag only drops the errno side
    # effect: the result of every math call is unchanged.
    set_source_files_properties(hal/gd32/adc_stream.c PROPERTIES COMPILE_OPTIONS -fno-math-errno)
    # -Wno-conversion override for hal/gd32/pwm.c (#109) deleted here: #82
    # lands the one-line cast in pwm_timer_index() that was the only site
    # -Wconversion flagged, so this source needs no override any more and
    # -Wconversion now covers it like everything else in the list above.
    # Pull in the GigaDevice firmware-library wrapper
    # (vendor/gd32_firmware_library/CMakeLists.txt, Alp-authored glue).  The
    # library itself is GigaDevice's code and is NOT in this repository: run
    # tools/fetch_gd32_library.sh to clone it, pin- and hash-verified, into
    # vendor/gd32_firmware_library/upstream.  The wrapper fatal-errors with
    # that instruction when it is missing.
    # GD32_VENDOR_DIR overrides the wrapper directory (a dir holding a
    # CMakeLists.txt, upstream/ and patches/); empty = the in-repo wrapper.
    set(GD32_VENDOR_DIR "" CACHE PATH "Override for vendor/gd32_firmware_library (wrapper dir)")
    if(GD32_VENDOR_DIR)
        set(_GD32_VENDOR_DIR ${GD32_VENDOR_DIR})
    else()
        set(_GD32_VENDOR_DIR ${CMAKE_CURRENT_SOURCE_DIR}/vendor/gd32_firmware_library)
    endif()
    if(NOT EXISTS ${_GD32_VENDOR_DIR}/CMakeLists.txt)
        message(FATAL_ERROR
            "BRIDGE_HAL_BACKEND=gd32 selected but "
            "${_GD32_VENDOR_DIR}/CMakeLists.txt is missing.\n"
            "Omit -DGD32_VENDOR_DIR to use the in-repo wrapper "
            "(vendor/gd32_firmware_library), then run tools/fetch_gd32_library.sh.")
    endif()
    # #127: refuse to produce an image that hangs before main().
    #
    # The STOCK vendor system_gd32g5x3.c selects __SYSTEM_CLOCK_216M_PLL_HXTAL,
    # and its system_clock_216m_hxtal() body is
    #     if(0U == (RCU_CTL & RCU_CTL_HXTALSTB)){ while(1){ } }
    # -- no timeout escape, no fallback, with HXTAL_STARTUP_TIMEOUT only
    # 0x0FFFF.  On this SoM HXTALSTB never sets, so the part spins there
    # forever and never reaches main(): SPI and I2C never come up, and the
    # flashed image looks bricked with no diagnostic.  The in-repo wrapper
    # applies patches/system_gd32g5x3-irc8m.patch to a build-tree copy, which
    # selects __SYSTEM_CLOCK_216M_PLL_IRC8M and boots.
    #
    # Before this check, a standalone clone pointed at a vendor tree with no
    # clock patch configured, compiled, linked and produced a .bin with no
    # #error, no warning and no runtime check anywhere -- the failure only
    # showed up as a dead board on a bench.  Fail at CONFIGURE time instead.
    #
    # The opt-out exists for compile-and-link builds against a custom
    # GD32_VENDOR_DIR that carries no patch.  Its name is the documentation:
    # anything built with it on must not be flashed.
    option(BRIDGE_ALLOW_STOCK_SYSTEM_INIT
        "Build against the vendor's STOCK SystemInit(). The resulting image HANGS before main() on this SoM -- compile/link checks only, never flash it."
        OFF)
    if(NOT EXISTS ${_GD32_VENDOR_DIR}/patches/system_gd32g5x3-irc8m.patch)
        if(BRIDGE_ALLOW_STOCK_SYSTEM_INIT)
            message(WARNING
                "BRIDGE_ALLOW_STOCK_SYSTEM_INIT=ON and no clock patch found at\n"
                "  ${_GD32_VENDOR_DIR}/patches/system_gd32g5x3-irc8m.patch\n"
                "Building against the STOCK vendor SystemInit(). The image this "
                "produces HANGS in system_clock_216m_hxtal() waiting for HXTALSTB "
                "and never reaches main() on this SoM. NOT FLASHABLE -- "
                "compile-and-link verification only (#127).")
        else()
            message(FATAL_ERROR
                "No clock patch found at\n"
                "  ${_GD32_VENDOR_DIR}/patches/system_gd32g5x3-irc8m.patch\n"
                "The stock vendor SystemInit() selects __SYSTEM_CLOCK_216M_PLL_HXTAL, "
                "whose system_clock_216m_hxtal() spins `while(1){}` forever when "
                "HXTALSTB never sets -- which is what this SoM does. The resulting "
                "image is flashable and hangs before main(), with SPI and I2C never "
                "coming up.\n"
                "Omit -DGD32_VENDOR_DIR to use the in-repo wrapper (it carries the "
                "IRC8M patch), or pass "
                "-DBRIDGE_ALLOW_STOCK_SYSTEM_INIT=ON if you are only compiling and "
                "linking and will NOT flash the result (#127).")
        endif()
    endif()

    add_subdirectory(${_GD32_VENDOR_DIR} ${CMAKE_BINARY_DIR}/vendors/gd32_firmware_library)
    # gd32g5x3.h #error-guards on the device-family macro; pick
    # GD32G553 since the V2N's supervisor is the GD32G553MEY7TR.
    # The vendor archive also accepts GD32G533 for the smaller
    # part-family variant.  PUBLIC so consumers of the library
    # (chiefly the gd32-bridge executable below) also see it.
    target_compile_definitions(gd32_firmware_library PUBLIC GD32G553)
    # Make the project's libopt.h selector visible to the vendor
    # library's own .c sources -- gd32g5x3.h transitively includes
    # gd32g5x3_libopt.h, and the vendor library's compile units
    # don't have `hal/` on their include path otherwise.
    target_include_directories(gd32_firmware_library PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/hal)
    # -Os here too (#26): the vendor library gets no compile-option
    # override anywhere else in its own CMakeLists.txt, so without this
    # it links at gcc's implicit -O0 even once the firmware targets
    # below are pinned to -Os -- confirmed against a vendor object's
    # `Tag_ABI_optimization_goals` build attribute, which read "Aggressive
    # Debug" before this line existed.
    target_compile_options(gd32_firmware_library PRIVATE -Os)
else()
    message(FATAL_ERROR "Unknown BRIDGE_HAL_BACKEND='${BRIDGE_HAL_BACKEND}' (expected: stub | gd32).")
endif()

# Firmware *release* version (own semver; source of truth firmware-version.txt).
file(STRINGS ${CMAKE_CURRENT_SOURCE_DIR}/firmware-version.txt GD32_BRIDGE_FW_VERSION LIMIT_COUNT 1)
message(STATUS "gd32-bridge firmware version: ${GD32_BRIDGE_FW_VERSION}")

# GET_BUILD_ID payload: "<fw-version>+<git-sha-prefix>", exactly 20 chars
# (protocol.c _Static_asserts the length).  Baked at BUILD time by
# cmake/gen_build_id.cmake into a generated header, regenerated on every
# build and copied only-if-different -- so a HEAD move OR a version bump
# re-bakes the id on the next incremental build with NO reconfigure.
# (The old configure-time placeholder went stale on exactly those two
# axes; an OTA bench upgrade check failed on it 2026-06-04.)
set(GD32_BRIDGE_BUILD_ID_HEADER_DIR ${CMAKE_BINARY_DIR}/generated)
add_custom_target(gd32-build-id
    COMMAND ${CMAKE_COMMAND}
        -DVERSION_FILE=${CMAKE_CURRENT_SOURCE_DIR}/firmware-version.txt
        -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
        -DOUT_HEADER=${GD32_BRIDGE_BUILD_ID_HEADER_DIR}/gd32_bridge_build_id.h
        -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/gen_build_id.cmake
    BYPRODUCTS ${GD32_BRIDGE_BUILD_ID_HEADER_DIR}/gd32_bridge_build_id.h
    COMMENT "Baking gd32-bridge build-id (version + git sha)")

# Common per-target config: Cortex-M33 + thumb + hard-float, the build-id
# header, includes, the vendor lib + .hex/.bin emission (gd32 backend only;
# the stub backend has no Reset_Handler so objcopy of a sectionless ELF
# fails).  Literal output paths sidestep a $<TARGET_FILE:> GENERATE-step
# failure on Generic-system toolchains.
function(gd32_firmware_target tgt linker_script)
    target_include_directories(${tgt} PRIVATE ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/hal
                               ${GD32_BRIDGE_BUILD_ID_HEADER_DIR})
    # The generated gd32_bridge_build_id.h carries GD32_BRIDGE_BUILD_ID;
    # protocol.c includes it when this flag is set (and keeps its
    # hermetic placeholder fallback for non-CMake consumers like the
    # SDK-side transport unit tests).  The old per-target
    # GD32_BRIDGE_FW_VERSION define was consumed by no source file --
    # deleted; the version rides inside the build-id.
    target_compile_definitions(${tgt} PRIVATE GD32_BRIDGE_HAVE_BUILD_ID_HEADER)
    add_dependencies(${tgt} gd32-build-id)
    if(BRIDGE_I2CM_INTERNAL_PULLUP)
        target_compile_definitions(${tgt} PRIVATE BRIDGE_I2CM_INTERNAL_PULLUP=1)
    endif()
    if(BRIDGE_TIMING_STATS)
        target_compile_definitions(${tgt} PRIVATE BRIDGE_TIMING_STATS=1)
    endif()
    if(BRIDGE_SPI_FAST_REINIT)
        target_compile_definitions(${tgt} PRIVATE BRIDGE_SPI_FAST_REINIT=1)
    else()
        target_compile_definitions(${tgt} PRIVATE BRIDGE_SPI_FAST_REINIT=0)
    endif()
    if(NOT BRIDGE_CLOCK_HXTAL)
        target_compile_definitions(${tgt} PRIVATE BRIDGE_CLOCK_IRC8M_ONLY=1)
    endif()
    if(BRIDGE_CLOCK_HXTAL AND BRIDGE_CLOCK_HXTAL_AT_BOOT)
        target_compile_definitions(${tgt} PRIVATE BRIDGE_CLOCK_HXTAL_AT_BOOT=1)
    endif()
    # -Os pinned directly here (not via CMAKE_BUILD_TYPE) so it applies
    # unconditionally to every target and can't be silently lost by an
    # invocation that sets no build type -- which is exactly what both
    # the documented command and CI's stub-build job do (#26).  -Os beats
    # -O0 (56 vs 20 instructions on the crc16_ccitt_false framing hot
    # path, #26/#104) on both size and speed for this codebase: -O2 comes
    # out bigger AND slower on that same function on this target/gcc
    # combination (24 instructions), so there is no size/speed trade-off
    # being made here. Placed in target_compile_options (not
    # CMAKE_C_FLAGS) so it wins over any -O a caller passes via
    # CMAKE_C_FLAGS: CMake places target_compile_options after
    # CMAKE_<LANG>_FLAGS on the command line, and gcc honours the last -O
    # given.
    #
    # Hard-float (#353): the GD32G553's Cortex-M33 has the single-precision
    # FPv5 FPU, so float maths runs as VFP instructions instead of libgcc
    # soft-float calls, and float arguments travel in s0-s15.  The vendor
    # library wrapper (vendor/gd32_firmware_library/CMakeLists.txt) MUST use
    # the same -mfpu/-mfloat-abi: hard- and soft-float objects do not link
    # together.  The bootloader goes through this same function and links the
    # same gd32_firmware_library archive, so it is hard-float too.  The FPU is
    # switched on at the top of the vendor SystemInit() (CPACR CP10/CP11, then
    # DSB+ISB from the patch in vendor/gd32_firmware_library/patches/).
    # SystemInit() is itself compiled C, so the wrapper builds that one file
    # with -mgeneral-regs-only: nothing before the enable can use an FP
    # register.  tools/check_fpu_enable.py checks this in the linked images.
    target_compile_options(${tgt} PRIVATE
        -mcpu=cortex-m33 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard -Os
        -ffunction-sections -fdata-sections
        -Wall -Wextra -Wshadow -Wpedantic -Wconversion -Werror)
    target_link_options(${tgt} PRIVATE
        -mcpu=cortex-m33 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard
        -Wl,--gc-sections -nostartfiles -T${linker_script})
    if(BRIDGE_HAL_BACKEND STREQUAL "gd32")
        target_link_libraries(${tgt} PRIVATE gd32_firmware_library)
        set(_bin ${CMAKE_BINARY_DIR}/${tgt})
        # The linked file carries CMAKE_EXECUTABLE_SUFFIX (.elf, set just
        # below project() above) -- that's objcopy's input.  The
        # .hex/.bin outputs stay named off the bare target, matching the
        # README's documented artifact names.
        set(_elf ${_bin}${CMAKE_EXECUTABLE_SUFFIX})
        add_custom_command(TARGET ${tgt} POST_BUILD
            COMMAND ${CMAKE_OBJCOPY} -O ihex   ${_elf} ${_bin}.hex
            COMMAND ${CMAKE_OBJCOPY} -O binary ${_elf} ${_bin}.bin
            BYPRODUCTS ${_bin}.hex ${_bin}.bin)
    endif()
endfunction()

if(NOT BRIDGE_OTA_PARTITIONED)
    # Default: a single full-flash image (linked at 0x08000000).  OTA is
    # inert (ota_dispatch -> STATUS_NOSUPPORT); this is the bench/test image.
    add_executable(gd32-bridge ${GD32_BRIDGE_SOURCES})
    gd32_firmware_target(gd32-bridge ${CMAKE_SOURCE_DIR}/toolchain/gd32g553_flash.ld)
else()
    # OTA Path-A armed: a bootloader at flash base + the app linked for each
    # A/B slot (vector table relocated via SCB->VTOR at boot).  Silicon-
    # validated 2026-06-04 for A->B update + rollback; a fresh B->A update
    # has NOT been exercised.  Still HIL-gated: a bug bricks the part, and
    # this HW revision has no host-driven SWD reflash.
    if(NOT BRIDGE_HAL_BACKEND STREQUAL "gd32")
        message(FATAL_ERROR "BRIDGE_OTA_PARTITIONED requires BRIDGE_HAL_BACKEND=gd32.")
    endif()
    message(STATUS "gd32-bridge: OTA Path-A ARMED (bootloader + A/B slots) -- HIL-gated; A->B + rollback validated, B->A untested")

    # ota_layout.h is the source of truth for slot geometry.  Parse the
    # simple hexadecimal defines here instead of copying their values into
    # the build, and reconfigure whenever the header changes.
    set(_OTA_LAYOUT_H ${CMAKE_CURRENT_SOURCE_DIR}/src/ota_layout.h)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${_OTA_LAYOUT_H})
    foreach(_constant IN ITEMS OTA_SLOT_A_BASE OTA_SLOT_B_BASE OTA_SLOT_SIZE)
        file(STRINGS ${_OTA_LAYOUT_H} _constant_line
             REGEX "^#define[ \t]+${_constant}[ \t]+0x[0-9A-Fa-f]+u")
        list(LENGTH _constant_line _constant_count)
        if(NOT _constant_count EQUAL 1)
            message(FATAL_ERROR
                "Could not parse exactly one ${_constant} hexadecimal define from ${_OTA_LAYOUT_H}")
        endif()
        string(REGEX REPLACE
               "^#define[ \t]+${_constant}[ \t]+(0x[0-9A-Fa-f]+)u.*$" "\\1"
               ${_constant} "${_constant_line}")
    endforeach()
    set(APP_SLOT_LEN ${OTA_SLOT_SIZE})

    # One base argument drives all three representations that must agree:
    # the generated linker FLASH origin and the C macro used by VTOR/OTA.
    # app_slot_base.S is preprocessed with that exact macro and exports it as
    # an absolute linker symbol, so the linker ASSERT observes what the
    # firmware compiler actually saw.  Keeping these in one helper removes
    # the independently maintained literal pair that made a legal A/B swap
    # invisible to the old compile-time checks (#78).
    function(gd32_app_slot_target tgt slot_name slot_base)
        set(APP_SLOT_BASE ${slot_base})
        set(_linker_script ${CMAKE_BINARY_DIR}/gd32g553_slot_${slot_name}.ld)
        configure_file(${CMAKE_SOURCE_DIR}/toolchain/gd32g553_app_slot.ld.in
                       ${_linker_script} @ONLY)

        # src/trial_marker.c: only the two OTA-slot targets ever run as a
        # trial candidate, so only they carry the marker (see that file's
        # header comment).
        add_executable(${tgt} ${GD32_BRIDGE_SOURCES} src/app_slot_base.S
                       src/trial_marker.c)
        gd32_firmware_target(${tgt} ${_linker_script})
        target_compile_definitions(${tgt} PRIVATE
            BRIDGE_OTA_PARTITIONED=1 BRIDGE_APP_SLOT_BASE=${slot_base}u)
    endfunction()

    gd32_app_slot_target(gd32-bridge-slot-a a ${OTA_SLOT_A_BASE})
    gd32_app_slot_target(gd32-bridge-slot-b b ${OTA_SLOT_B_BASE})

    # Build-time gate (bench fact 2026-09-26 follow-up): fail the build if
    # the produced slot image does not actually carry a findable,
    # confirm-capable trial marker sitting where the linker script's
    # `.trial_marker` section actually put it -- tools/check_trial_marker.py
    # runs the identical bounded scan ota_image_trial_capable()
    # (src/ota_layout.h) does against the just-built .bin, THEN
    # cross-checks the found offset against `.trial_marker`'s linked VMA
    # (read out of the .elf via arm-none-eabi-objdump, --elf/--slot-base
    # below) rather than trusting either side alone.  Only meaningful once
    # the .bin/.elf exist (gd32 backend; the stub backend has no
    # Reset_Handler to objcopy).
    if(BRIDGE_HAL_BACKEND STREQUAL "gd32")
        find_package(Python3 COMPONENTS Interpreter REQUIRED)
        add_custom_command(TARGET gd32-bridge-slot-a POST_BUILD
            COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_trial_marker.py
                ${CMAKE_BINARY_DIR}/gd32-bridge-slot-a.bin
                --elf ${CMAKE_BINARY_DIR}/gd32-bridge-slot-a${CMAKE_EXECUTABLE_SUFFIX}
                --slot-base ${OTA_SLOT_A_BASE}
            COMMENT "Checking gd32-bridge-slot-a.bin for a trial-capability marker")
        add_custom_command(TARGET gd32-bridge-slot-b POST_BUILD
            COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_trial_marker.py
                ${CMAKE_BINARY_DIR}/gd32-bridge-slot-b.bin
                --elf ${CMAKE_BINARY_DIR}/gd32-bridge-slot-b${CMAKE_EXECUTABLE_SUFFIX}
                --slot-base ${OTA_SLOT_B_BASE}
            COMMENT "Checking gd32-bridge-slot-b.bin for a trial-capability marker")
    endif()

    add_executable(gd32-bootloader
        src/boot/boot_main.c
        src/boot/boot_decide.c
        src/crc32.c
        hal/gd32_libc_stubs.c)
    gd32_firmware_target(gd32-bootloader ${CMAKE_SOURCE_DIR}/toolchain/gd32g553_bootloader.ld)
    # This target intentionally does not consume GD32_BRIDGE_SOURCES. Keep the
    # core-fault recorder explicit so boot-time faults cannot fall back to the
    # vendor startup's weak Default_Handler aliases (#100).
    target_sources(gd32-bootloader PRIVATE hal/gd32/fault_diag.c hal/gd32/fault_handlers.c)
endif()
