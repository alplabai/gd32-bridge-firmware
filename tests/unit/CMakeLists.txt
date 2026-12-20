# SPDX-License-Identifier: Apache-2.0
#
# HOST unit tests for the bridge firmware.  Configured SEPARATELY from the
# top-level firmware build, which cross-compiles for the Cortex-M33 and must
# not have a host toolchain spliced into it:
#
#   cmake -S tests/unit -B build-tests
#   cmake --build build-tests
#   ctest --test-dir build-tests --output-on-failure
#
# The `ota` and `transport_spi` suites moved here from alp-sdk when the firmware
# split into its own repository (alp-sdk ADR 0031).  They link the REAL firmware
# sources against hal/bridge_hw_stub.c; transport_i2c uses the injectable fake
# so non-idempotent commands can expose duplicate dispatches (#4).  The framing
# and dispatcher sources under test are the same code paths the device runs.
#
# `crc32` (#26 C2, #104) pins the table-driven ota_crc32() bit-identical to
# the bit-serial implementation it replaced, against a reference copy of the
# old algorithm kept local to the test file, plus the standard CRC-32 check
# value and the streaming/chunked seed contract src/ota.c's h_write depends
# on.
#
# `crc16` (#26, #104) is the same proof for src/protocol.c's table-driven
# crc16_ccitt_false() -- the FRAMING CRC, called twice per round trip.  It
# links protocol.c itself (not a standalone crc16.c/.h -- see the comment
# ahead of crc16_table[] in protocol.c for why) plus the same firmware
# dependencies the transport suites use; their test HAL backends differ below.
#
# `protocol` and `transport_i2c` link tests/unit/fake/bridge_hw_fake.c INSTEAD
# of the stub.  The stub answers BRIDGE_HW_ERR_NOTIMPL for nearly
# everything, so only about two hardware opcodes can reach STATUS_OK through it,
# which left src/protocol.c's reply encoding and its BRIDGE_HW_ERR_* -> STATUS_*
# ladders unreachable from any host test.  The fake is injectable (a forced return
# code per function) and resettable, trading the real HAL for reachability.  It is
# test-only and lives under tests/unit/ so no firmware build can pick it up.
cmake_minimum_required(VERSION 3.20)
project(gd32-bridge-unit-tests LANGUAGES C)

enable_testing()

set(FW ${CMAKE_CURRENT_SOURCE_DIR}/../..)

# The suites use `#include <zephyr/ztest.h>`; tests/unit/zephyr/ztest.h
# satisfies it and forwards to the shim, which keeps the suite sources
# byte-identical to the originals.
add_library(ztest_shim STATIC ztest_shim.c)
target_include_directories(ztest_shim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

# The shim registers cases with __attribute__((constructor)), which MSVC does
# not implement -- so this build is GCC/Clang only.  Say that outright rather
# than letting cl.exe fail later on an unrecognised /Wextra.
if(NOT CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    message(FATAL_ERROR
        "The unit tests need GCC or Clang (got '${CMAKE_C_COMPILER_ID}'): the "
        "ztest shim registers cases via __attribute__((constructor)).
"
        "On Windows, configure with -DCMAKE_C_COMPILER=gcc or run them in WSL.")
endif()

# Warnings are errors here: these tests exist to catch bounds and framing bugs,
# and a silent -Wconversion in the firmware sources is exactly that class.
set(TEST_FLAGS -std=c11 -Wall -Wextra -Werror)

# --- ota: OTA state machine, partitioned path armed ------------------------
#
# The flash read/program seams are redirected into a host buffer by the weak
# ota_fmc_* overrides inside the test source, so no raw 32-bit flash address is
# ever dereferenced on a 64-bit host.
#
# Built TWICE off the same source (#3): ota.c derives the compile-time
# OTA_RUNNING_SLOT from -DBRIDGE_APP_SLOT_BASE (see ota.c), and that
# derivation is only exercised for the value it is actually built with --
# an A-resident-only test build would never compile the OTA_SLOT_B_BASE
# arm of the #elif chain.
#
# protocol.c + bootloader.c + bridge_hw_stub.c (bench fact 2026-09-26):
# the trial/confirm BUSY gate lives in protocol_dispatch(), which this
# suite's ota_dispatch()-only predecessor never linked -- added so the
# gate can be driven end to end (ota_boot_init() -> protocol_dispatch()
# BUSY -> ota_confirm_tick()) against the real dispatcher, for both slot
# builds.
#
# The two bases below are PARSED out of src/ota_layout.h -- the same
# header ota.c includes -- rather than hand-copied, so this copy cannot
# drift silently against it.  The top-level CMakeLists.txt now parses the
# same definitions, and its app_slot_base.S witness makes the linker verify
# the compiled macro against the generated FLASH origin (#78).
# tools/gen_ota_metadata.py also parses its layout constants from this header,
# so firmware, linker and factory provisioning share one flash map (#2).
set(_OTA_LAYOUT_H ${FW}/src/ota_layout.h)
file(STRINGS ${_OTA_LAYOUT_H} _OTA_SLOT_A_BASE_LINE
     REGEX "^#define[ \t]+OTA_SLOT_A_BASE[ \t]+0x[0-9A-Fa-f]+u")
file(STRINGS ${_OTA_LAYOUT_H} _OTA_SLOT_B_BASE_LINE
     REGEX "^#define[ \t]+OTA_SLOT_B_BASE[ \t]+0x[0-9A-Fa-f]+u")
string(REGEX MATCH "0x[0-9A-Fa-f]+u" _OTA_SLOT_A_BASE "${_OTA_SLOT_A_BASE_LINE}")
string(REGEX MATCH "0x[0-9A-Fa-f]+u" _OTA_SLOT_B_BASE "${_OTA_SLOT_B_BASE_LINE}")
if(NOT _OTA_SLOT_A_BASE OR NOT _OTA_SLOT_B_BASE)
    message(FATAL_ERROR
        "tests/unit/CMakeLists.txt: could not parse OTA_SLOT_A_BASE / "
        "OTA_SLOT_B_BASE out of ${_OTA_LAYOUT_H} -- has the #define layout changed?")
endif()
foreach(_slot A B)
    string(TOLOWER "${_slot}" _slot_lc)
    set(_tgt test_ota_slot_${_slot_lc})
    add_executable(${_tgt}
        ota/src/test_ota.c
        ${FW}/src/ota.c
        ${FW}/src/crc32.c
        ${FW}/src/protocol.c
        ${FW}/src/boot_config.c
        ${FW}/src/bootloader/bootloader.c
        ${FW}/hal/bridge_hw_stub.c
    )
    target_include_directories(${_tgt} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/ota ${FW}/src ${FW}/hal)
    target_compile_definitions(${_tgt} PRIVATE
        BRIDGE_OTA_PARTITIONED BRIDGE_OTA_TEST_HOOKS GD32G553
        BRIDGE_APP_SLOT_BASE=${_OTA_SLOT_${_slot}_BASE})
    target_compile_options(${_tgt} PRIVATE ${TEST_FLAGS})
    target_link_libraries(${_tgt} PRIVATE ztest_shim)
    add_test(NAME ota_slot_${_slot_lc} COMMAND ${_tgt})
endforeach()

# --- boot_decide: real bootloader metadata/image selection (#153) ---------
#
# boot_main.c mixes the decision with CMSIS handoff and main(), so the pure
# selection lives in src/boot/boot_decide.c.  This target supplies an address
# mapper for fake flash and executes the exact newest-first/fallback logic the
# bootloader calls on silicon.
add_executable(test_boot_decide
    boot_decide/src/test_boot_decide.c
    ${FW}/src/boot/boot_decide.c
    ${FW}/src/crc32.c
)
target_include_directories(test_boot_decide PRIVATE ${FW}/src ${FW}/src/boot)
target_compile_options(test_boot_decide PRIVATE ${TEST_FLAGS})
target_link_libraries(test_boot_decide PRIVATE ztest_shim)
add_test(NAME boot_decide COMMAND test_boot_decide)

# --- crc32: table-driven CRC-32 pinned bit-identical to bit-serial ---------
add_executable(test_crc32
    crc32/src/test_crc32.c
    ${FW}/src/crc32.c
)
target_include_directories(test_crc32 PRIVATE ${FW}/src ${FW}/hal)
target_compile_options(test_crc32 PRIVATE ${TEST_FLAGS})
target_link_libraries(test_crc32 PRIVATE ztest_shim)
add_test(NAME crc32 COMMAND test_crc32)

# --- crc16: table-driven framing CRC-16 pinned bit-identical to bit-serial -
add_executable(test_crc16
    crc16/src/test_crc16.c
    ${FW}/src/protocol.c
    ${FW}/src/boot_config.c
    ${FW}/src/bootloader/bootloader.c
    ${FW}/src/ota.c
    ${FW}/src/crc32.c
    ${FW}/hal/bridge_hw_stub.c
)
target_include_directories(test_crc16 PRIVATE ${FW}/src ${FW}/hal)
target_compile_options(test_crc16 PRIVATE ${TEST_FLAGS})
target_link_libraries(test_crc16 PRIVATE ztest_shim)
add_test(NAME crc16 COMMAND test_crc16)

# --- transport_spi: transport + dispatcher over the stub HAL ---------------
add_executable(test_transport_spi
    transport_spi/src/test_transport_spi.c
    ${FW}/src/transport_spi.c
    ${FW}/src/protocol.c
    ${FW}/src/boot_config.c
    ${FW}/src/bootloader/bootloader.c
    ${FW}/src/ota.c
    ${FW}/src/crc32.c
    ${FW}/hal/bridge_hw_stub.c
)
target_include_directories(test_transport_spi PRIVATE ${FW}/src ${FW}/hal)
target_compile_options(test_transport_spi PRIVATE ${TEST_FLAGS})
target_link_libraries(test_transport_spi PRIVATE ztest_shim)
add_test(NAME transport_spi COMMAND test_transport_spi)

# --- timing_stats: opt-in SPI round-trip cycle stats (#104) ----------------
# The same firmware sources as transport_spi, built WITH -DBRIDGE_TIMING_STATS
# (the flag is per-target, so the transport_spi suite above keeps testing the
# default, zero-cost path).
add_executable(test_timing_stats
    timing_stats/src/test_timing_stats.c
    ${FW}/src/timing_stats.c
    ${FW}/src/transport_spi.c
    ${FW}/src/protocol.c
    ${FW}/src/boot_config.c
    ${FW}/src/bootloader/bootloader.c
    ${FW}/src/ota.c
    ${FW}/src/crc32.c
    ${FW}/hal/bridge_hw_stub.c
)
target_include_directories(test_timing_stats PRIVATE ${FW}/src ${FW}/hal)
target_compile_definitions(test_timing_stats PRIVATE BRIDGE_TIMING_STATS=1)
target_compile_options(test_timing_stats PRIVATE ${TEST_FLAGS})
target_link_libraries(test_timing_stats PRIVATE ztest_shim)
add_test(NAME timing_stats COMMAND test_timing_stats)

# --- clock_source: HXTAL-bypass / IRC8M-fallback sequencing -----------------
#
# Pure logic (no vendor header): the same clock_source.c the device runs,
# driven through a fake ops table modelling HXTALEN/HXTALBPS/HXTALSTB.
add_executable(test_clock_source
    clock_source/src/test_clock_source.c
    ${FW}/hal/gd32/clock_source.c
)
target_include_directories(test_clock_source PRIVATE ${FW}/hal/gd32)
target_compile_options(test_clock_source PRIVATE ${TEST_FLAGS})
target_link_libraries(test_clock_source PRIVATE ztest_shim)
add_test(NAME clock_source COMMAND test_clock_source)

# --- clock_hw: the real register ops against an RCU/TIMER14 simulation -------
#
# clock_hw.c + clock_source.c linked against tests/unit/clock_hw/mock, a
# register-file simulation that logs the ORDER of bit writes and models
# HXTALSTB / PLLSTB / SCSS with simulated time (cycle-counter reads advance it).
# Built three times, like the firmware: default (host-requested HXTAL),
# HXTAL-at-boot, and IRC8M-only.
foreach(_variant default at_boot irc8m_only)
    if(_variant STREQUAL "default")
        set(_src clock_hw/src/test_clock_hw.c)
        set(_defs "")
    elseif(_variant STREQUAL "at_boot")
        set(_src clock_hw/src/test_clock_hw_variants.c)
        set(_defs BRIDGE_CLOCK_HXTAL_AT_BOOT=1)
    else()
        set(_src clock_hw/src/test_clock_hw_variants.c)
        set(_defs BRIDGE_CLOCK_IRC8M_ONLY=1)
    endif()
    add_executable(test_clock_hw_${_variant}
        ${_src}
        clock_hw/mock/mock_hw.c
        ${FW}/hal/gd32/clock_hw.c
        ${FW}/hal/gd32/clock_source.c
    )
    target_include_directories(test_clock_hw_${_variant} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/clock_hw/mock
        ${FW}/hal/gd32
        ${FW}/hal
    )
    target_compile_definitions(test_clock_hw_${_variant} PRIVATE ${_defs})
    target_compile_options(test_clock_hw_${_variant} PRIVATE ${TEST_FLAGS})
    target_link_libraries(test_clock_hw_${_variant} PRIVATE ztest_shim)
    add_test(NAME clock_hw_${_variant} COMMAND test_clock_hw_${_variant})
endforeach()

# --- fault_diag: CFSR/SYSCFG_STAT -> fault_record_t decode (issue #36) ------
#
# Pure logic, no vendor register header (see hal/gd32/fault_diag.h) -- the
# only slice of the fault-handler fix that's host-testable at all, since no
# CI job compiles hal/gd32/*.c (issue #77).
add_executable(test_fault_diag
    fault_diag/src/test_fault_diag.c
    ${FW}/hal/gd32/fault_diag.c
)
target_include_directories(test_fault_diag PRIVATE ${FW}/hal/gd32)
target_compile_options(test_fault_diag PRIVATE ${TEST_FLAGS})
target_link_libraries(test_fault_diag PRIVATE ztest_shim)
add_test(NAME fault_diag COMMAND test_fault_diag)

# --- i2c_event_priority: simultaneous I2C0 EV-flag ordering (#136) --------
#
# RBNE and ADDSEND clear independently in hardware.  This pure selector pins
# the required final-byte-before-repeated-start precedence without attempting
# to host-model the complete vendor I2C register block.
add_executable(test_i2c_event_priority
    i2c_event_priority/src/test_i2c_event_priority.c
    ${FW}/hal/gd32/i2c_event_priority.c
)
target_include_directories(test_i2c_event_priority PRIVATE ${FW}/hal/gd32)
target_compile_options(test_i2c_event_priority PRIVATE ${TEST_FLAGS})
target_link_libraries(test_i2c_event_priority PRIVATE ztest_shim)
add_test(NAME i2c_event_priority COMMAND test_i2c_event_priority)

# --- reset_reason: boot-time RCU_RSTSCK snapshot + diagnostic decode (#56) -
#
# The real backend reads this sticky, clear-on-RSTFC register exactly once at
# boot.  The helper has no vendor-header dependency so these raw register
# shaped values prove the documented power-on value cannot mask WDT/SW causes.
add_executable(test_reset_reason
    reset_reason/src/test_reset_reason.c
    ${FW}/hal/gd32/reset_reason.c
)
target_include_directories(test_reset_reason PRIVATE ${FW}/hal/gd32)
target_compile_options(test_reset_reason PRIVATE ${TEST_FLAGS})
target_link_libraries(test_reset_reason PRIVATE ztest_shim)
add_test(NAME reset_reason COMMAND test_reset_reason)

# --- timer_sync_iti: (slave, master) -> SYSCFG ITIx router code (gh#42) ----
#
# The lookup table has no vendor-register dependency, so it lives in its own
# translation unit and is tested directly here.  The production HAL body is
# additionally linked against a minimal vendor-API mock in the next target.
add_executable(test_timer_sync_iti
    timer_sync_iti/src/test_timer_sync_iti.c
    ${FW}/hal/gd32/timer_sync_iti.c
)
target_include_directories(test_timer_sync_iti PRIVATE ${FW}/hal/gd32)
target_compile_options(test_timer_sync_iti PRIVATE ${TEST_FLAGS})
target_link_libraries(test_timer_sync_iti PRIVATE ztest_shim)
add_test(NAME timer_sync_iti COMMAND test_timer_sync_iti)

# --- power_wake: fail-closed wake-bitmap validation (gh#107) --------------
#
# Link the real power.c against the smallest possible PMU/RTC mock.  The mock
# counts every vendor/transport call, so the suite proves unsupported bits
# return before any hardware side effect -- and fails if production stops
# calling the vendor-independent predicate in power_wake.h.
add_executable(test_power_wake
    power_wake/src/test_power_wake.c
    power_wake/mock/mock_power.c
    ${FW}/hal/gd32/power.c
)
target_include_directories(test_power_wake PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/power_wake/mock
    ${FW}/hal/gd32
    ${FW}/hal
    ${FW}/src
)
target_compile_options(test_power_wake PRIVATE ${TEST_FLAGS})
target_link_libraries(test_power_wake PRIVATE ztest_shim)
add_test(NAME power_wake COMMAND test_power_wake)

# --- timer_sync: production timer-sync/PWM guard + register-call sequence ---
#
# Links the REAL hal/gd32/timer_sync.c and pwm.c against a minimal vendor-API
# mock. This pins #142's fail-closed TIMER19 rejection and #89's no-forced-UPG
# guard at the responsible layers. It also prevents the canonical compact wire
# ids from drifting back to peripheral numbers (#194).
add_executable(test_timer_sync
    timer_sync/src/test_timer_sync.c
    ${FW}/hal/gd32/pwm.c
    ${FW}/hal/gd32/pwm_set.c
    ${FW}/hal/gd32/pwm_preload_transaction.c
    ${FW}/hal/gd32/timer_sync.c
    ${FW}/hal/gd32/timer_sync_iti.c
    ${FW}/hal/gd32/timer_sync_master.c
)
target_include_directories(test_timer_sync PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/timer_sync/mock
    ${FW}/hal
    ${FW}/hal/gd32
)
target_compile_options(test_timer_sync PRIVATE ${TEST_FLAGS})
target_link_libraries(test_timer_sync PRIVATE ztest_shim)
add_test(NAME timer_sync COMMAND test_timer_sync)

# --- pwm_preload_transaction: coherent PWM shadow update boundary (#177) --
#
# Links the real update-inhibit transaction against a tiny register/CMSIS
# mock.  The callback models the CAR + CHxCV + mirror sequence and proves it
# sees UPDIS with interrupts masked; the test also pins the crucial rule that
# restoring UPDIS does not resurrect stale CTL0 control bits.
add_executable(test_pwm_preload_transaction
    pwm_preload_transaction/src/test_pwm_preload_transaction.c
    ${FW}/hal/gd32/pwm_preload_transaction.c
)
target_include_directories(test_pwm_preload_transaction PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/pwm_preload_transaction/mock
    ${FW}/hal/gd32
)
target_compile_options(test_pwm_preload_transaction PRIVATE ${TEST_FLAGS})
target_link_libraries(test_pwm_preload_transaction PRIVATE ztest_shim)
add_test(NAME pwm_preload_transaction COMMAND test_pwm_preload_transaction)

# --- i2c_timeout: clock-derived shared-bus stretch ceiling (#150) ---------
#
# The vendor I2C register calls are covered by the GD32 backend build; this
# vendor-header-free helper pins the timeout arithmetic at both normal and
# Deep-sleep APB1 clocks, so a later clock-tree change cannot silently turn
# the 25 ms timeout-detection window into hundreds of milliseconds.
add_executable(test_i2c_timeout
    i2c_timeout/src/test_i2c_timeout.c
    ${FW}/hal/gd32/i2c_timeout.c
)
target_include_directories(test_i2c_timeout PRIVATE ${FW}/hal/gd32)
target_compile_options(test_i2c_timeout PRIVATE ${TEST_FLAGS})
target_link_libraries(test_i2c_timeout PRIVATE ztest_shim)
add_test(NAME i2c_timeout COMMAND test_i2c_timeout)

# --- i2c_recovery: I2CEN=0 read-back spin bound (#251) ---------------------
#
# The vendor register poke (I2C_CTL0/RCU_I2C0RST) is covered by the GD32
# backend build; this vendor-header-free policy pins the escalation
# threshold so an unbounded spin (the bug: dev's I2CEN=0 read-back looped
# forever with no watchdog to recover it) cannot regress silently.
add_executable(test_i2c_recovery
    i2c_recovery/src/test_i2c_recovery.c
)
target_include_directories(test_i2c_recovery PRIVATE ${FW}/hal/gd32)
target_compile_options(test_i2c_recovery PRIVATE ${TEST_FLAGS})
target_link_libraries(test_i2c_recovery PRIVATE ztest_shim)
add_test(NAME i2c_recovery COMMAND test_i2c_recovery)

# --- gpio_grouped: production GPIO port grouping + promotion order (#198) --
#
# Links the real hal/gd32/gpio.c against a minimal register/API mock.  This
# pins the one-ISTAT-snapshot/one-final-BOP-write policy per touched port and
# proves that newly promoted pins are preloaded before their mode changes.
add_executable(test_gpio_grouped
    gpio_grouped/src/test_gpio_grouped.c
    ${FW}/hal/gd32/gpio.c
)
target_include_directories(test_gpio_grouped PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/gpio_grouped/mock
    ${FW}/hal
    ${FW}/hal/gd32
)
target_compile_options(test_gpio_grouped PRIVATE ${TEST_FLAGS})
target_link_libraries(test_gpio_grouped PRIVATE ztest_shim)
add_test(NAME gpio_grouped COMMAND test_gpio_grouped)

# --- tmu_q31_scale: Q31 FACTOR band-selection logic (gd32-bridge#46) -------
#
# hal/gd32/tmu.c itself needs the Cortex-M33 vendor register headers and is
# compiled by no CI job (issue #77).  The FACTOR band arithmetic has no such
# dependency, so it lives in its own translation unit (hal/gd32/tmu_q31_scale.c,
# no gd32g5x3.h include) purely so it can be linked and tested here.
add_executable(test_tmu_q31_scale
    tmu_q31_scale/src/test_tmu_q31_scale.c
    ${FW}/hal/gd32/tmu_q31_scale.c
)
target_include_directories(test_tmu_q31_scale PRIVATE ${FW}/hal/gd32)
target_compile_options(test_tmu_q31_scale PRIVATE ${TEST_FLAGS})
target_link_libraries(test_tmu_q31_scale PRIVATE ztest_shim)
add_test(NAME tmu_q31_scale COMMAND test_tmu_q31_scale)

# --- pwm_ownership: timer-wide one-shot sibling guard (issue #87) ---------
add_executable(test_pwm_ownership pwm_ownership/src/test_pwm_ownership.c)
target_include_directories(test_pwm_ownership PRIVATE ${FW}/hal/gd32)
target_compile_options(test_pwm_ownership PRIVATE ${TEST_FLAGS})
target_link_libraries(test_pwm_ownership PRIVATE ztest_shim)
add_test(NAME pwm_ownership COMMAND test_pwm_ownership)

# --- pwm_gd32: real PWM validation + register-apply seam (#168) -----------
add_executable(test_pwm_gd32
    pwm_gd32/src/test_pwm_gd32.c
    ztest_shim.c
    ${FW}/hal/gd32/pwm_set.c
)
target_include_directories(test_pwm_gd32 PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${FW}/hal
    ${FW}/hal/gd32
)
target_compile_options(test_pwm_gd32 PRIVATE ${TEST_FLAGS})
add_test(NAME pwm_gd32 COMMAND test_pwm_gd32)

# --- adc_seq: GD32 ADC register-sequence gate -------------------------------
#
# #77 means no CI job compiles hal/gd32/*.c -- the stub build above links
# only hal/bridge_hw_stub.c.  This target links the REAL hal/gd32/adc.c +
# hal/gd32/adc_stream.c, unmodified, against a hand-written mock of the GD32
# vendor header (adc_seq/mock/gd32g5x3.h) so the two register sequences
# PR #80's review asked for by name -- ROVF cleared before adc_enable, and
# calibration run after every adc_enable on the request path -- are pinned
# by a real assertion instead of a diff read.  See adc_seq/mock/gd32g5x3.h's
# top comment for exactly what the mock does and does not model.
add_executable(test_adc_seq
    adc_seq/src/test_adc_seq.c
    adc_seq/mock/mock_gd32.c
    ${FW}/hal/gd32/adc.c
    ${FW}/hal/gd32/adc_stream.c
    ${FW}/hal/gd32/adc_stream2.c
    ${FW}/hal/gd32/vref.c
    # adc_dsp_chain.c carries the chain pool + adc_dsp_chain_p1_capable()
    # that adc_stream.c's pump-side config functions call.  It was split
    # out of adc_stream.c by #69/#70 AFTER this target was written, so the
    # original two-file list left adc_dsp_chains / adc_dsp_chain_release /
    # adc_dsp_chain_p1_capable undefined at link once this branch merged
    # dev.  Vendor-header-free by design, so it needs no mock.
    ${FW}/hal/gd32/adc_dsp_chain.c
)
target_include_directories(test_adc_seq PRIVATE
    ${FW}/hal
    ${FW}/hal/gd32
    ${FW}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/adc_seq/mock
)
target_compile_options(test_adc_seq PRIVATE ${TEST_FLAGS})
# adc_stream.c's FFT-window math (__builtin_cosf/sqrtf) lowers to real libm
# calls on a host compiler with no -ffreestanding; the M33 build never needs
# this because CMSIS-DSP/arm-none-eabi's libm supplies them implicitly.
target_link_libraries(test_adc_seq PRIVATE ztest_shim m)
add_test(NAME adc_seq COMMAND test_adc_seq)

# --- adc_seq_timing: the same suite with -DBRIDGE_TIMING_STATS ---------------
# The per-sample DSP pump and READ2 counters live in adc_stream.c behind
# TS_ONLY().  Building the whole adc_seq suite again with the option on proves
# the instrumented build behaves the same, and runs the one case
# (#ifdef BRIDGE_TIMING_STATS) that checks the two counters record.
add_executable(test_adc_seq_timing
    adc_seq/src/test_adc_seq.c
    adc_seq/mock/mock_gd32.c
    ${FW}/hal/gd32/adc.c
    ${FW}/hal/gd32/adc_stream.c
    ${FW}/hal/gd32/adc_stream2.c
    ${FW}/hal/gd32/vref.c
    ${FW}/hal/gd32/adc_dsp_chain.c
    ${FW}/src/timing_stats.c
)
target_include_directories(test_adc_seq_timing PRIVATE
    ${FW}/hal
    ${FW}/hal/gd32
    ${FW}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/adc_seq/mock
)
target_compile_definitions(test_adc_seq_timing PRIVATE BRIDGE_TIMING_STATS=1)
target_compile_options(test_adc_seq_timing PRIVATE ${TEST_FLAGS})
target_link_libraries(test_adc_seq_timing PRIVATE ztest_shim m)
add_test(NAME adc_seq_timing COMMAND test_adc_seq_timing)

# Both adc_seq builds link non-PIE.  adc_stream.c hands the FFT block its input
# buffer as a uint32_t address (the vendor fft_parameter_struct field).  In a
# non-PIE Linux host executable that address fits in 32 bits, so the mock's
# mock_fft_real_addr is a usable pointer and the FFT pump wrap test can read
# what the pump fed the transform.  The test asserts the image is below 4 GiB
# before it dereferences the address.
include(CheckPIESupported)
check_pie_supported(LANGUAGES C)
set_target_properties(test_adc_seq test_adc_seq_timing PROPERTIES POSITION_INDEPENDENT_CODE OFF)

# --- fac_inline: hal/gd32/fac_inline.h against stand-in FAC registers --------
# The adc_seq mock routes the pump's inline FAC helpers through its
# vendor-named functions (it models the Y buffer), so the helpers' own bodies
# are compiled here, unchanged, over host variables with the vendor macros'
# types and widths (fac_inline/regs/gd32g5x3.h).
add_executable(test_fac_inline fac_inline/src/test_fac_inline.c)
target_include_directories(test_fac_inline PRIVATE
    ${FW}/hal/gd32
    ${CMAKE_CURRENT_SOURCE_DIR}/fac_inline/regs
)
target_compile_options(test_fac_inline PRIVATE ${TEST_FLAGS})
target_link_libraries(test_fac_inline PRIVATE ztest_shim)
add_test(NAME fac_inline COMMAND test_fac_inline)

# --- adc_e2e: CMD_ADC_READ over SPI through the REAL transport + protocol + adc.c --
#
# adc_seq tests adc.c against hand-built callbacks; adc_burst_reply tests
# protocol.c over a fake HAL.  Neither sees the done-callback identity contract
# between them (protocol_deferred_abort -> bridge_hw_adc_read_abort matches the
# pointer protocol.c registered).  This target links all three for real over the
# adc_seq vendor mock.  hal/bridge_hw_stub.c supplies the non-ADC bridge_hw_*
# (GPIO, PWM, ...) the dispatcher references, through adc_e2e/stub_no_adc.c, a
# build of the stub with its ADC entry points compiled out, so the real
# hal/gd32/adc*.c definitions are the only ones and no linker override is needed.
add_executable(test_adc_e2e
    adc_e2e/src/test_adc_e2e.c
    adc_seq/mock/mock_gd32.c
    ${FW}/src/transport_spi.c
    ${FW}/src/protocol.c
    ${FW}/src/bootloader/bootloader.c
    ${FW}/src/ota.c
    ${FW}/src/boot_config.c
    ${FW}/src/crc32.c
    ${FW}/hal/gd32/adc.c
    ${FW}/hal/gd32/adc_stream.c
    ${FW}/hal/gd32/adc_stream2.c
    ${FW}/hal/gd32/vref.c
    ${FW}/hal/gd32/adc_dsp_chain.c
    adc_e2e/stub_no_adc.c
)
target_include_directories(test_adc_e2e PRIVATE
    ${FW}/src
    ${FW}/hal
    ${FW}/hal/gd32
    ${CMAKE_CURRENT_SOURCE_DIR}/adc_seq/mock
)
target_compile_options(test_adc_e2e PRIVATE ${TEST_FLAGS})
target_link_libraries(test_adc_e2e PRIVATE ztest_shim m)
add_test(NAME adc_e2e COMMAND test_adc_e2e)

# --- status_deferred_guard: STATUS_DEFERRED never goes on the wire ----------
#
# Both transports map the dispatcher's internal 0xFE marker to a CRC-valid
# STATUS_IO at the staging site.  Unreachable through the real dispatcher, so
# the REAL transport_spi.c + transport_i2c.c run against a fake protocol layer
# that returns 0xFE on demand.
add_executable(test_status_deferred_guard
    status_deferred_guard/src/test_status_deferred_guard.c
    ${FW}/src/transport_spi.c
    ${FW}/src/transport_i2c.c
)
target_include_directories(test_status_deferred_guard PRIVATE ${FW}/src ${FW}/hal)
target_compile_options(test_status_deferred_guard PRIVATE ${TEST_FLAGS})
target_link_libraries(test_status_deferred_guard PRIVATE ztest_shim)
add_test(NAME status_deferred_guard COMMAND test_status_deferred_guard)

# --- adc_stream2: READ2 accounting + BEGIN2 arithmetic (v0.15) ---------------
#
# Links ONLY hal/gd32/adc_stream2.c, the vendor-header-free half of BEGIN2/READ2
# (overrun skip / GUARD / delivered index / discontinuity sentinel, the pace
# timer's realised rate, the conversion-time model, VREF_MEASURED).  The
# hardware half runs against the register mock in the adc_seq suite above.
add_executable(test_adc_stream2
    adc_stream2/src/test_adc_stream2.c
    ${FW}/hal/gd32/adc_stream2.c
)
target_include_directories(test_adc_stream2 PRIVATE ${FW}/hal ${FW}/hal/gd32 ${FW}/src)
target_compile_options(test_adc_stream2 PRIVATE ${TEST_FLAGS})
target_link_libraries(test_adc_stream2 PRIVATE ztest_shim)
add_test(NAME adc_stream2 COMMAND test_adc_stream2)

# --- fmc_ota_guard: the #79 address guard, header-only, no GD32 register
# dependency (see hal/fmc_ota_guard.h) -------------------------------------
add_executable(test_fmc_ota_guard fmc_ota_guard/src/test_fmc_ota_guard.c)
target_include_directories(test_fmc_ota_guard PRIVATE ${FW}/src ${FW}/hal)
target_compile_definitions(test_fmc_ota_guard PRIVATE
    BRIDGE_OTA_PARTITIONED BRIDGE_APP_SLOT_BASE=0x0800A000u)
target_compile_options(test_fmc_ota_guard PRIVATE ${TEST_FLAGS})
target_link_libraries(test_fmc_ota_guard PRIVATE ztest_shim)
add_test(NAME fmc_ota_guard COMMAND test_fmc_ota_guard)

# --- adc_burst_reply: CMD_ADC_READ over SPI is DEFERRED ----------------------
#
# The CS-rising path only arms the conversion burst; the burst's DMA-complete
# interrupt stages the reply.  Links the REAL transport_spi.c + protocol.c over
# the fake HAL, whose bridge_hw_fake_adc_async_complete() plays that interrupt,
# to pin: nothing (not even the previous command's reply) is served while the
# burst runs, the staged reply is whole and matches the synchronous one, and a
# newer request / transport error / drain bound / HAL failure each leave one
# coherent reply and no stranded burst.  The HAL half is the adc_seq suite.
add_executable(test_adc_burst_reply
    adc_burst_reply/src/test_adc_burst_reply.c
    ${FW}/src/transport_spi.c
    ${FW}/src/protocol.c
    ${FW}/src/bootloader/bootloader.c
    ${FW}/src/ota.c
    ${FW}/src/boot_config.c
    ${FW}/src/crc32.c
    fake/bridge_hw_fake.c
)
target_include_directories(test_adc_burst_reply PRIVATE
    ${FW}/src
    ${FW}/hal
    ${CMAKE_CURRENT_SOURCE_DIR}/fake
)
target_compile_options(test_adc_burst_reply PRIVATE ${TEST_FLAGS})
target_link_libraries(test_adc_burst_reply PRIVATE ztest_shim)
add_test(NAME adc_burst_reply COMMAND test_adc_burst_reply)

# --- transport_i2c: transport + dispatcher over the injectable fake HAL ----
add_executable(test_transport_i2c
    transport_i2c/src/test_transport_i2c.c
    ${FW}/src/transport_i2c.c
    ${FW}/src/protocol.c
    ${FW}/src/boot_config.c
    ${FW}/src/bootloader/bootloader.c
    ${FW}/src/ota.c
    ${FW}/src/crc32.c
    fake/bridge_hw_fake.c
)
target_include_directories(test_transport_i2c PRIVATE
    ${FW}/src
    ${FW}/hal
    ${CMAKE_CURRENT_SOURCE_DIR}/fake
)
target_compile_options(test_transport_i2c PRIVATE ${TEST_FLAGS})
target_link_libraries(test_transport_i2c PRIVATE ztest_shim)
add_test(NAME transport_i2c COMMAND test_transport_i2c)

# --- transport_i2c_maxlen: full-capacity I2C reply staging --------------------
#
# v0.15's I2C opcode allow-list means no real opcode yields a 65-byte reply on
# I2C, so transport_i2c.c is linked here against a stand-in protocol_dispatch()
# that fabricates one.  Pins the staging buffer capacity the end-to-end
# transport_i2c suite can no longer reach.
add_executable(test_transport_i2c_maxlen
    transport_i2c_maxlen/src/test_transport_i2c_maxlen.c
    ${FW}/src/transport_i2c.c
)
target_include_directories(test_transport_i2c_maxlen PRIVATE ${FW}/src ${FW}/hal)
target_compile_options(test_transport_i2c_maxlen PRIVATE ${TEST_FLAGS})
target_link_libraries(test_transport_i2c_maxlen PRIVATE ztest_shim)
add_test(NAME transport_i2c_maxlen COMMAND test_transport_i2c_maxlen)

# --- protocol: dispatcher over a TEST-ONLY injectable fake HAL -------------
#
# hal/bridge_hw_stub.c answers BRIDGE_HW_ERR_NOTIMPL for essentially every
# call, so it can only ever prove STATUS_OK on the opcodes with no hardware
# dependency (PING/GET_VERSION/GET_BUILD_ID/LINK_FEATURES) -- the rest of
# src/protocol.c's 1025 lines goes untouched by the stub-backed suites.
# fake/bridge_hw_fake.c stands in for hal/bridge_hw_stub.c here instead, so
# every opcode's success path AND its BRIDGE_HW_ERR_* -> STATUS_* mapping is
# reachable.  Not -DBRIDGE_OTA_PARTITIONED (matching transport_spi/
# transport_i2c, not the standalone `ota` target above): the 0xF0..0xFF OTA
# range is exercised here only as the inert, unpartitioned default.
add_executable(test_protocol
    protocol/src/test_protocol.c
    protocol/src/test_protocol_v015.c
    fake/bridge_hw_fake.c
    ${FW}/src/protocol.c
    ${FW}/src/boot_config.c
    ${FW}/src/bootloader/bootloader.c
    ${FW}/src/ota.c
    ${FW}/src/crc32.c
)
target_include_directories(test_protocol PRIVATE ${FW}/src ${FW}/hal ${CMAKE_CURRENT_SOURCE_DIR}/fake)
target_compile_options(test_protocol PRIVATE ${TEST_FLAGS})
target_link_libraries(test_protocol PRIVATE ztest_shim)
add_test(NAME protocol COMMAND test_protocol)

# --- boot_config: opt-in persistent PD11 / IO29 SDIO_MUX_EN-high flag (alp-sdk #2697)
# Header-only src/boot_config.h through the real protocol_dispatch() over the
# fake HAL; flash is a host page behind the weak ota_fmc_* seams.
add_executable(test_boot_config
    boot_config/src/test_boot_config.c
    fake/bridge_hw_fake.c
    ${FW}/src/protocol.c
    ${FW}/src/boot_config.c
    ${FW}/src/bootloader/bootloader.c
    ${FW}/src/ota.c
    ${FW}/src/crc32.c
)

# --- i2cm: I2C3 master proxy (v0.17) -- job state machine + wire handlers ---
#
# hal/gd32/i2cm_core.c (vendor-header-free) is driven against fake bus ops;
# the CMD_I2CM_* handlers in src/protocol.c run over the same injectable fake
# HAL the `protocol` suite uses.  The polled register driver hal/gd32/i2cm.c
# needs the vendor headers and a bus, so it is covered by the gd32 backend
# build and the bench instead.
add_executable(test_i2cm
    i2cm/src/test_i2cm.c
    fake/bridge_hw_fake.c
    ${FW}/hal/gd32/i2cm_core.c
    ${FW}/src/protocol.c
    ${FW}/src/boot_config.c
    ${FW}/src/bootloader/bootloader.c
    ${FW}/src/ota.c
    ${FW}/src/crc32.c
)
target_include_directories(test_boot_config PRIVATE ${FW}/src ${FW}/hal ${CMAKE_CURRENT_SOURCE_DIR}/fake)
target_compile_options(test_boot_config PRIVATE ${TEST_FLAGS})
target_link_libraries(test_boot_config PRIVATE ztest_shim)
add_test(NAME boot_config COMMAND test_boot_config)

target_include_directories(test_i2cm PRIVATE ${FW}/src ${FW}/hal ${FW}/hal/gd32 ${CMAKE_CURRENT_SOURCE_DIR}/fake)
target_compile_options(test_i2cm PRIVATE ${TEST_FLAGS})
target_link_libraries(test_i2cm PRIVATE ztest_shim)
add_test(NAME i2cm COMMAND test_i2cm)

# --- adc_dsp: chain pool + chain_bind capability validation (#69, #70) -----
#
# Links ONLY hal/gd32/adc_dsp_chain.c -- the chain pool + bind-time validator
# split out of hal/gd32/adc_stream.c specifically because it touches ZERO
# GD32 vendor symbols (no "gd32g5x3.h").  adc_stream.c itself is NOT linked
# here: it pulls the vendor header for the FAC/FFT register-level pump, which
# this suite cannot exercise on a host.  Instead this target supplies its own
# definition of adc_streams[] (test_adc_dsp.c) so cases can drive `in_use` /
# `dsp_bound` / `dsp_terminal` directly -- the same "fake state instead of a
# real HAL" trade the `protocol` suite above makes, for the same reason.
add_executable(test_adc_dsp
    adc_dsp/src/test_adc_dsp.c
    ${FW}/hal/gd32/adc_dsp_chain.c
)
target_include_directories(test_adc_dsp PRIVATE ${FW}/hal ${FW}/hal/gd32)
target_compile_options(test_adc_dsp PRIVATE ${TEST_FLAGS})
target_link_libraries(test_adc_dsp PRIVATE ztest_shim)
add_test(NAME adc_dsp COMMAND test_adc_dsp)

# --- protocol_vectors: the firmware-side consumer of tests/protocol_vectors.txt
#     CONTRIBUTING.md claims (#31 finding E5) -------------------------------
#
# Feeds the canonical vectors' own bytes through the REAL transport_spi.c /
# transport_i2c.c -> protocol.c seams (stub-backed, unpartitioned OTA) and
# asserts the emitted reply bytes.  Before this target, nothing under
# tests/unit/ read tests/protocol_vectors.txt at all -- the only automation
# touching the file was the generator's own regenerate-and-diff, a comparison
# with itself (see issue #68's postmortem: that comparison stayed green
# through a whole-file CRC byte-order inversion).
#
# The vectors are baked into a generated header (not parsed at test runtime)
# by tests/gen_protocol_vectors_header.py, mirroring cmake/gen_build_id.cmake's
# generate-don't-parse precedent -- see that script's docstring.  Regenerated
# on every build; never committed.
find_package(Python3 COMPONENTS Interpreter REQUIRED)
set(PV_TXT ${FW}/tests/protocol_vectors.txt)
set(PV_GEN_DIR ${CMAKE_CURRENT_BINARY_DIR}/protocol_vectors_gen)
set(PV_GEN_HEADER ${PV_GEN_DIR}/protocol_vectors_gen.h)
add_custom_command(
    OUTPUT ${PV_GEN_HEADER}
    COMMAND ${Python3_EXECUTABLE} ${FW}/tests/gen_protocol_vectors_header.py
            ${PV_TXT} ${PV_GEN_HEADER}
    DEPENDS ${PV_TXT} ${FW}/tests/gen_protocol_vectors_header.py
    COMMENT "Generating protocol_vectors_gen.h from tests/protocol_vectors.txt")
add_custom_target(protocol-vectors-header DEPENDS ${PV_GEN_HEADER})

add_executable(test_protocol_vectors
    protocol_vectors/src/test_protocol_vectors.c
    ${FW}/src/transport_spi.c
    ${FW}/src/transport_i2c.c
    ${FW}/src/protocol.c
    ${FW}/src/boot_config.c
    ${FW}/src/bootloader/bootloader.c
    ${FW}/src/ota.c
    ${FW}/src/crc32.c
    ${FW}/hal/bridge_hw_stub.c
)
add_dependencies(test_protocol_vectors protocol-vectors-header)
target_include_directories(test_protocol_vectors PRIVATE ${FW}/src ${FW}/hal ${PV_GEN_DIR})
target_compile_options(test_protocol_vectors PRIVATE ${TEST_FLAGS})
target_link_libraries(test_protocol_vectors PRIVATE ztest_shim)
add_test(NAME protocol_vectors COMMAND test_protocol_vectors)

# --- protocol_vectors_fake: the v0.15 vectors the stub cannot reach ----------
#
# The gd32-shaped 0x1F grant, the ATTN refusal under a debugger, the BEGIN2 /
# READ2 replies and a BATCH that executes need a backend that implements
# ADC_STREAM2 / ATTN.  Same generated vector header as protocol_vectors above,
# driven through the real transport_spi.c -> protocol.c over the fake HAL.
add_executable(test_protocol_vectors_fake
    protocol_vectors_fake/src/test_protocol_vectors_fake.c
    fake/bridge_hw_fake.c
    ${FW}/src/transport_spi.c
    ${FW}/src/protocol.c
    ${FW}/src/bootloader/bootloader.c
    ${FW}/src/ota.c
    ${FW}/src/boot_config.c
    ${FW}/src/crc32.c
)
add_dependencies(test_protocol_vectors_fake protocol-vectors-header)
target_include_directories(test_protocol_vectors_fake PRIVATE
    ${FW}/src ${FW}/hal ${CMAKE_CURRENT_SOURCE_DIR}/fake ${PV_GEN_DIR})
target_compile_options(test_protocol_vectors_fake PRIVATE ${TEST_FLAGS})
target_link_libraries(test_protocol_vectors_fake PRIVATE ztest_shim)
add_test(NAME protocol_vectors_fake COMMAND test_protocol_vectors_fake)

# --- spi_dma_arm_status: gh#268 arm-failure status/counter -----------------
#
# hal/gd32/spi_dma_arm_status.c is the vendor-header-free half of the
# gh#268 fix: spi_dma_arm_rx()/spi_dma_arm_tx() (hal/transport_hw_gd32.c)
# now return bool and call this on a spi_dma_disable_confirm() timeout so a
# failed arm is counted and surfaced via spi_dma_error_pending instead of
# silently leaving the channel unarmed.  transport_hw_gd32.c itself is NOT
# linked here (it pulls "gd32g5x3.h" plus the full SPI+I2C register
# surface, same adc_stream.c trade the adc_dsp target above documents) --
# this pins the shared side-effect helper directly.
add_executable(test_spi_dma_arm_status
    spi_dma_arm_status/src/test_spi_dma_arm_status.c
    ${FW}/hal/gd32/spi_dma_arm_status.c
)
target_include_directories(test_spi_dma_arm_status PRIVATE ${FW}/hal/gd32)
target_compile_options(test_spi_dma_arm_status PRIVATE ${TEST_FLAGS})
target_link_libraries(test_spi_dma_arm_status PRIVATE ztest_shim)
add_test(NAME spi_dma_arm_status COMMAND test_spi_dma_arm_status)

# --- transport_hw_cs_exti: CS-edge EXTI handler clears its group on EVERY exit -
#
# Links (by #include) the REAL hal/transport_hw_gd32.c against a minimal
# vendor-API mock.  The handler used to `return` early on its quiesce-timeout
# and DMA/SPI-error paths, skipping the EXTI_PD0 group clear, so EXTI line 8
# stayed pending and the vector re-entered forever.  i2c_timeout.c is the only
# other firmware TU the file needs.
add_executable(test_transport_hw_cs_exti
    transport_hw_cs_exti/src/test_transport_hw_cs_exti.c
    ${FW}/hal/gd32/i2c_event_priority.c
    ${FW}/hal/gd32/i2c_timeout.c
    ${FW}/hal/gd32/spi_dma_arm_status.c
)
target_include_directories(test_transport_hw_cs_exti PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/transport_hw_cs_exti/mock
    ${FW}/hal
    ${FW}/hal/gd32
    ${FW}/src
)
# The vendor calls are swallowed by the mock, so the arguments built for them
# are legitimately unused, and DMA addresses are 32-bit device words that a
# 64-bit host pointer cast truncates.
target_compile_options(test_transport_hw_cs_exti PRIVATE ${TEST_FLAGS}
    -Wno-unused-variable -Wno-unused-parameter -Wno-unused-but-set-variable
    -Wno-pointer-to-int-cast)
target_link_libraries(test_transport_hw_cs_exti PRIVATE ztest_shim)
# Opt-in SPI fast re-init (gh#165): this build compiles the fast path in; the
# `_default` twin below keeps the shipped default (always reset) under test.
target_compile_definitions(test_transport_hw_cs_exti PRIVATE BRIDGE_SPI_FAST_REINIT=1)
add_test(NAME transport_hw_cs_exti COMMAND test_transport_hw_cs_exti)

add_executable(test_transport_hw_cs_exti_default
    transport_hw_cs_exti/src/test_transport_hw_cs_exti.c
    ${FW}/hal/gd32/i2c_event_priority.c
    ${FW}/hal/gd32/i2c_timeout.c
    ${FW}/hal/gd32/spi_dma_arm_status.c
)
target_include_directories(test_transport_hw_cs_exti_default PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/transport_hw_cs_exti/mock
    ${FW}/hal
    ${FW}/hal/gd32
    ${FW}/src
)
target_compile_options(test_transport_hw_cs_exti_default PRIVATE ${TEST_FLAGS}
    -Wno-unused-variable -Wno-unused-parameter -Wno-unused-but-set-variable
    -Wno-pointer-to-int-cast)
target_link_libraries(test_transport_hw_cs_exti_default PRIVATE ztest_shim)
add_test(NAME transport_hw_cs_exti_default COMMAND test_transport_hw_cs_exti_default)

# --- main_boot_order: gh#304 main() calls ota_boot_init() in the right slot --
#
# Builds the REAL src/main.c (main renamed) against recording stubs; its
# weak bridge_hw_init/bridge_hw_tick are overridden and the first tick
# longjmps out of the endless loop.
add_executable(test_main_boot_order
    main_boot_order/src/test_main_boot_order.c
    ${FW}/src/main.c
)
target_compile_definitions(test_main_boot_order PRIVATE main=fw_main)
target_include_directories(test_main_boot_order PRIVATE ${FW}/src ${FW}/hal)
target_compile_options(test_main_boot_order PRIVATE ${TEST_FLAGS})
target_link_libraries(test_main_boot_order PRIVATE ztest_shim)
add_test(NAME main_boot_order COMMAND test_main_boot_order)
