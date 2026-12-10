@page firmware_gd32_bridge_index GD32 bridge firmware

# gd32-bridge

> **This repository holds the GD32G553 bridge FIRMWARE only.**
> The wire contract, the host-side driver and all hardware metadata stay in
> [alplabai/alp-sdk](https://github.com/alplabai/alp-sdk) — the dependency runs
> firmware -> alp-sdk, never the other way, so alp-sdk owns the contract it
> publishes. Extracted from `alp-sdk:firmware/gd32-bridge` with history intact
> (alp-sdk#1370): this is product firmware programmed on Alp Lab's line, on a
> different cadence and under different authority from the SDK.
>
> The frame-parser fuzz harness deliberately stays in alp-sdk
> (`tests/fuzz/gd32_bridge_frame_fuzz.c`): it consumes peer-supplied data and
> cross-checks its CRC against this firmware's `crc16_ccitt_false`, so it must
> keep linking the real `src/protocol.c`. Point it here with
> `-DALP_GD32_BRIDGE_FIRMWARE_DIR=<this checkout>`.

Firmware that runs on the **GigaDevice GD32G553MEY7TR** supervisor
MCU on the E1M-X V2N / V2N-M1 SoMs.  Serves the Renesas RZ/V2N host
over the **hybrid SPI + I2C bridge** documented in
[`docs/gd32-bridge-protocol.md` (alp-sdk)](https://github.com/alplabai/alp-sdk/blob/main/docs/gd32-bridge-protocol.md).

This tree is a **separate compile artifact** with its own toolchain
(ARM-GCC for Cortex-M33) and its own flash binary.  It is **not**
linked into the Zephyr-side `alp-sdk` library; the matching
host-side driver lives at [`chips/gd32g553/` (alp-sdk)](https://github.com/alplabai/alp-sdk/tree/main/chips/gd32g553/).

## Tree layout

```
gd32-bridge-firmware/
├── CMakeLists.txt          ← top-level build entry (host-built, cross-compiled)
├── README.md               ← this file
├── vendor/                 ← Alp-authored build glue for the GigaDevice library (wrapper
│                              CMake + clock patch); the library itself is fetched, not committed
├── toolchain/              ← ARM-GCC + linker script for GD32G553MEY7TR
├── hal/                    ← thin shims around the GigaDevice firmware library
├── src/
│   ├── main.c              ← startup + dispatch loop
│   ├── protocol.c          ← shared command-handler table  ← single source
│   ├── protocol.h          ← internal header
│   ├── transport_spi.c     ← SPI-slave receive + reply staging
│   ├── transport_i2c.c     ← I2C-slave receive + reply staging
│   ├── ota.c               ← OTA Path-A state machine
│   ├── crc32.c             ← CRC-32 (OTA image/metadata)
│   └── boot/, bootloader/  ← application bootloader
└── tests/
    └── protocol_vectors.txt  ← canonical CRC + wire vectors (shared with host tests)
```

The transport layer is **per-bus**, but every transport calls the
**same** `protocol_dispatch()` entry point so that adding an opcode
is a one-place change — never "fork the protocol".  This mirrors
the project-memory rule:

> Same command frame on both transports … one framing format, one
> command set, one set of reply codes; only the transport layer
> differs.

## Build

The CMake build runs **outside** the Zephyr build (the Renesas
side's `west build` does not descend here).  Invoke directly:

```bash
cmake -B build -DCMAKE_TOOLCHAIN_FILE=toolchain/arm-none-eabi.cmake
cmake --build build
```

`BRIDGE_HAL_BACKEND` defaults to `stub`, so this command emits only
`build/gd32-bridge.elf` — the stub backend links no vendor
`Reset_Handler`, so there's nothing for objcopy to extract into
`.hex`/`.bin`. For a flashable image, select the `gd32` backend. The
GigaDevice firmware library is **not** in this repository (it is GigaDevice's
code under its own terms, see [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md));
fetch it once from GigaDevice's official repository:

```bash
tools/fetch_gd32_library.sh        # pinned commit + tree-hash verified
cmake -B build -DCMAKE_TOOLCHAIN_FILE=toolchain/arm-none-eabi.cmake \
    -DBRIDGE_HAL_BACKEND=gd32
cmake --build build
```

The script clones `GigaDevice-GD32-MCU/GD32G5x3_Firmware_Library` tag `V1.5.0`
into `vendor/gd32_firmware_library/upstream/` (gitignored) and fails closed
unless the commit and the `Firmware/` tree hash match its pins. A verified
checkout is reused, so a cached `upstream/` works offline;
`GD32_LIBRARY_URL` points it at a local mirror (pins still enforced).
`GD32_VENDOR_DIR` is empty by default and only needed to substitute your own
wrapper directory. The build emits the monolithic
`build/gd32-bridge.elf` + `.hex` + `.bin` (OTA inert — the whole
`0xF0..0xFF` range answers `STATUS_NOSUPPORT`, so the image cannot
brick itself).

**A flashable image needs the IRC8M clock patch.** The stock vendor
`system_gd32g5x3.c` selects `__SYSTEM_CLOCK_216M_PLL_HXTAL`, whose startup
spins `while(1){}` waiting for `HXTALSTB` — which never sets on this SoM, so the
part hangs before `main()` and the flashed board looks bricked, with SPI and I2C
never coming up. The in-repo wrapper (`vendor/gd32_firmware_library/`) applies
`patches/system_gd32g5x3-irc8m.patch` to a build-directory copy of that file
(selects `__SYSTEM_CLOCK_216M_PLL_IRC8M` instead). A custom `GD32_VENDOR_DIR`
without `patches/system_gd32g5x3-irc8m.patch` fails configure with a clear
message. **`-DBRIDGE_ALLOW_STOCK_SYSTEM_INIT=ON`** silences that failure and links
the stock, hanging `SystemInit()` — compile-and-link coverage only; never pass
it for an image you intend to flash.

### System clock (IRC8M by default, HXTAL bypass on request)

The part has no crystal: OSCIN (PF0, pin E9) is driven single-ended by the
5L35023B SE2 output (22 ohm series, net `GD32_OSC`, test point TP88); OSCOUT
(PF1) is the E1M IO13 pad and is meant to stay a GPIO, because bypass mode
leaves it unused (a Phase 11 bench check, not something the vendor header
states). The shipped OTP image has SE2 free-running 32.768 kHz, which is why
`HXTALSTB` never set under the stock path. U-Boot patch 0013
(`meta-alp-sdk/recipes-bsp/u-boot/u-boot/0013-rzv2n-dev-ALP-E1M-clkgen-se2-gd32-hxtal.patch`,
shipped from som-0.2.3; alp-sdk `docs/soms/v2n.md`, "On-module clock generator
fixup") routes SE2 from DIV4 (PLL2 / OUTDIV4) = 24.576 MHz with volatile writes
to reg `0x24` = `0x8F` then reg `0x1F` = `0xC7` on every boot, and the next
build burns the same setting into the clock generator OTP. alp-sdk marks it
bench-unverified until a scope on TP88 reads 24.576 MHz at 1.8 V. 24.576 MHz is
the only source on any board.

**Boot is always the IRC8M 216 MHz PLL, exactly as before.** On current units
SE2 only reaches its final frequency when U-Boot configures the clock
generator, after the GD32 has booted, so locking the PLL to HXTAL
autonomously could be followed by a frequency change (e.g. locked at 8 MHz x
108, then SE2 moves to 24.576 MHz = a ~664 MHz overclock). The switch to the
external clock therefore happens only when the host asks:

- `bridge_clock_try_hxtal()` (`hal/gd32/clock_hw.c`) is the internal seam the
  protocol layer will call; the wire opcode (and the status fields) belong to
  the protocol 0.15 work, tracked in alplabai/gd32-bridge-firmware#330, and are
  deliberately not invented here. It is base-level only (it holds PRIMASK for
  up to ~23 ms). `bridge_clock_request_hxtal()` is the ISR-safe latch and
  `bridge_clock_tick()` (from `bridge_hw_tick()`) advances it. For the bench,
  writing 1 to the SWD variable `bridge_clock_hxtal_request` does the same.
- **Bus-quiet contract.** The switch runs only after the request has been
  latched AND both transports have been idle (CS high, no I2C transaction or
  address match pending) for 3 consecutive 50 ms ticks; a request that never
  gets quiet buses ends after ~10 s. The host must keep BOTH buses idle from the
  request until the status leaves RUNNING: the core clock stretches ~27x while
  the PLL is rebuilt and a transfer in flight can fail its CRC.
  `bridge_clock_switch_status` (SWD-readable now, the field the 0.15 opcode will
  report) is 0 IDLE, 1 PENDING, 2 RUNNING, 3 DONE_HXTAL, 4 DONE_FALLBACK (reason
  in `bridge_clock_fallback`), 5 REFUSED_BUSY.
- **Refused while supervised outputs run.** The switch is refused (status 5,
  nothing latched, no register touched) while any PWM channel (output or
  capture) or ADC stream is active, so no supervised output ever sees the
  period stretch; anything started after a successful switch uses the live
  prescaler. The quadrature encoders are not a blocker: they count external
  edges with no SYSCLK-derived period (only the input-filter time scales with
  the clock), are enabled at boot and have no session.
- `-DBRIDGE_CLOCK_HXTAL_AT_BOOT=ON` (default OFF) attempts it in
  `bridge_hw_init()` instead, for an SoM whose SE2 is right from POR via the
  clock generator OTP image. That attempt runs with the FWDGT already armed
  (except under an OTA trial, where the bootloader dog is already counting).

The sequence (`clock_hw.c`, sequencing in `clock_source.c`):

1. `CKMEN` off, `HXTALEN` off, then `RCU_CTL_HXTALBPS`, then `HXTALEN`;
2. wait for `HXTALSTB`, bounded by TIME (5 ms, DWT cycle counter against the
   live core clock; never an iteration count: the Deep-sleep wake runs this at
   8 MHz under PRIMASK);
3. **frequency check**: the on-chip HXTAL/32 trigger source
   (`TRIGSEL_INPUT_HXTAL_DIV32_TRIG`) is routed to TIMER14 `ITI14` and counted
   over a 2 ms DWT-timed window while SYSCLK is still IRC8M-derived; TIMER14,
   its SYSCFG routing and its TRIGSEL target are released afterwards (TIMER14 is
   used by nothing else in this firmware). The count is matched to the
   reference table below. This routing is taken from the vendor header and
   timer driver and has not run on silicon; if it counts nothing the result is
   the safe one (`FB_HXTAL_FREQ`, stay on IRC8M);
4. the PLL is moved onto HXTAL with that entry tuple: AHB steps /2 then /4
   before leaving the 216 MHz PLL and returns to /1 once SYSCLK is on IRC8M
   (the vendor Vcore step, `RCU_MODIFY_DE_2`), PLL off, reprogrammed, relocked,
   SYSCLK back to PLLP, then `CKMEN` armed;
5. on any failure HXTAL is stopped and the IRC8M 216 MHz PLL is rebuilt.

| OSCIN | HXTAL/32 | PLLPSC (field) | PLLN | PLL in | VCO | SYSCLK | band |
|---|---|---|---|---|---|---|---|
| 8 MHz | 250 kHz | /2 (1) | 108 | 4 MHz | 432 MHz | 216 MHz | +-3% |
| 12 MHz | 375 kHz | /3 (2) | 108 | 4 MHz | 432 MHz | 216 MHz | +-3% |
| 16 MHz | 500 kHz | /4 (3) | 108 | 4 MHz | 432 MHz | 216 MHz | +-3% |
| 20 MHz | 625 kHz | /5 (4) | 108 | 4 MHz | 432 MHz | 216 MHz | +-3% |
| 24.576 MHz | 768 kHz | /6 (5) | 105 | 4.096 MHz | 430.08 MHz | 215.04 MHz (-0.44%) | +-1% |

PLLP is /2 (field 0) throughout. There is no 24.000 MHz entry (no board feeds
it). Every tuple stays at (or, for 24.576 MHz, next to) the IRC8M path proven
4 MHz / 432 MHz input and VCO: the vendor header gives only the field ranges
(PLLPSC /1../16, PLLN 8..180, PLLP /2../8), not input/VCO limits. A 32.768 kHz
OSCIN never matches (`HXTALSTB` normally does not set inside the budget; if it
did, the count is ~2).

**Tolerance.** The count is taken against the IRC8M-derived core clock, so a
band has to hold the IRC8M own error plus quantisation (<= 0.2%). The IRC8M
datasheet figure is not in this tree and must be checked, so the bands are a
safety choice, not a measurement. The band is on the HXTAL/32 COUNT: a fast
IRC8M gives a LOW count and a slow one a HIGH count. 24.576 MHz, the only real
source, is +-1%: an IRC8M within 1% either way switches, one further off
refuses (`FB_HXTAL_FREQ`, stays on IRC8M; the safe direction). The unused
8/12/16/20 MHz entries keep +-3%. The bands do not overlap (closest pair, 20 and
24.576 MHz, is 23% apart), so a match is unambiguous.

**25 MHz must never be fed.** It has no tuple (it needs PLLPSC * PLLP to be a
multiple of 25) and is 1.7% above 24.576 MHz. With a true timebase it is
refused; it takes an IRC8M that is MORE THAN 0.7% FAST to pull it into the +-1%
band, and it would then be taken for 24.576 MHz (SYSCLK 218.75 MHz, +1.3% over
216). The part cannot prevent that, because the only reference is the IRC8M, so
SE2 must only ever be programmed by the alp-sdk U-Boot fixup (DIV4 route,
24.576 MHz; the next build burns the same setting into the OTP): no other path
may write the clock generator.

**SYSCLK is not always 216 MHz.** Everything derives from the live clock:
`SystemCoreClock` comes from `bridge_clock_core_update()` (the vendor
`SystemCoreClockUpdate()` hardcodes `HXTAL_VALUE` = 8 MHz as the PLL input and is
no longer called), the I2C timing reads `bridge_clock_apb1_hz()`, SysTick is
re-sized after every change, and the PWM / ADC-pacing timer prescalers use
`bridge_timer_prescaler()` (`/215` at 215.04 MHz, not a stale `/216`).
`bridge_core_clock_matches` now means "SYSCLK is what the active selection is
meant to produce". The 216 MHz literals left in `gd32_common.h`
(`PWM_TIMER_CLK_HZ`, `BRIDGE_ADC_PACE_CLK_HZ`, `ADC_READ_ADCCK_HZ`) are nominal
IRC8M-path values and program no hardware. A timer configured before a switch
keeps its old prescaler, which is why the switch is refused while PWM or ADC
streaming is active. `bridge_hw_counter_read()` returns raw core-clock ticks;
the core clock is not on the wire yet (#330), so a host that converts them
assumes 216 MHz and is 0.44% off after a 24.576 MHz switch.

**The host must never reprogram SE2 after the switch.** The clock monitor only
detects a STOPPED clock, not a changed one. The U-Boot sequence comes first;
Linux and userspace must not touch SE2 once the PLL runs from it.

**Boot / wake timing.** Waits are bounded by time, not spins. Typical cost with a
good clock is ~3 ms (HXTAL start well under 1 ms + the 2 ms count window + PLL
lock); SE2 off costs the 5 ms startup budget; the worst bounded chain (HXTAL up,
PLL refusing it, IRC8M PLL rebuilt) is 23 ms. The earlier 15-25 ms figure came
from a 1e6-iteration spin, which at the 8 MHz of a Deep-sleep wake is 1.2-1.9 s
under PRIMASK against the 445 ms minimum FWDGT window.

**Clock monitor.** If it reports HXTAL failure, `fault_nmi_entry` (only
`SYSCFG_STAT_CKMNMIIF`, tolerating the single-bit-ECC event bits) acknowledges
(`CKMEN` off, then `RCU_INT.CKMIC`, then `SYSCFG_STAT.CKMNMIIF`: without the RCU
clear the NMI re-fires forever), stops HXTAL, rebuilds the 216 MHz PLL from
IRC8M and RESUMES; any other NMI source, and a second CKM NMI while already on
IRC8M, keeps the record-and-reset policy. The part runs at 8 MHz inside that NMI
until the (bounded) PLL relock completes, and a transfer in flight at that
instant can fail its CRC. A CKM NMI that lands while a switch is in flight only
records; the thread side performs the fallback. `CKMEN` is cleared before
Deep-sleep entry and at the start of every restart (never HXTALEN, though,
while the PLL runs from it: a WFI that returns without sleeping leaves HXTAL and
its PLL live and only re-arms the monitor, and a restart that does happen leaves
the PLL locked and selected so the wake path skips its PLLEN replay), and the active source is
recorded before `CKMEN` is armed.

**Attempt marker.** `RTC_BKP9` holds `0x48545831` from just before an HXTAL PLL
switch until the first healthy `bridge_hw_tick()` after it (an OTA trial
included; arming the FWDGT is separate). A boot that finds it set refuses HXTAL
for that boot (`FB_PREV_BOOT_UNHEALTHY`). Limits: it does not help across a power
cycle where the backup domain is not retained, and a misclock that still reaches
a healthy tick is not caught by it (the frequency check covers part of that).

**Active source.** SWD-readable RAM symbols `bridge_clock_source`
(`BRIDGE_CLOCK_SRC_IRC8M` = 0, `BRIDGE_CLOCK_SRC_HXTAL` = 1),
`bridge_clock_input_hz` (0 = unknown / not in use, else the classified
reference: 8000000, 12000000, 16000000, 20000000 or 24576000) and `bridge_clock_fallback` (0 none,
1 build-disabled, 2 `HXTALSTB` timeout, 3 PLL fail, 4 CKM failure, 5 previous
attempt unhealthy, 6 frequency matches no reference, 7 the IRC8M PLL itself
would not relock (left on bare 8 MHz), 8 not requested yet). Nothing is on the
wire yet: no existing reply has a spare field, and a new field needs a protocol
bump, so a protocol 0.15 field will carry it.

**IRC8M-only build.** `-DBRIDGE_CLOCK_HXTAL=OFF` compiles the HXTAL path out
(`BRIDGE_CLOCK_IRC8M_ONLY`); the active source is then always IRC8M with
fallback 1. `tools/check_clock_override.py` checks both shapes (`--irc8m-only`
for the OFF build) and that the bootloader (named with `--bootloader`) never
links the HXTAL path; CI `clock-images` job runs it on the default and OFF
images.

**`-DBRIDGE_TIMING_STATS=ON`** (bench only, default OFF) records per-SPI-transaction
DWT cycle counts in a RAM struct read over SWD; see
[`docs/timing-stats.md`](docs/timing-stats.md).  OFF adds nothing to the image.

**`-DBRIDGE_OTA_PARTITIONED=ON`** (requires `BRIDGE_HAL_BACKEND=gd32`)
arms the in-system upgrade path and emits the partitioned set instead:
`gd32-bootloader` (32 KB at flash base), `gd32-bridge-slot-a` and
`gd32-bridge-slot-b` (the app linked per A/B slot, `.ramfunc` FMC loop
in RAM, `SCB->VTOR` relocated).  First-flash of a partitioned part also
needs the factory A/B metadata record —
[`tools/gen_ota_metadata.py`](tools/gen_ota_metadata.py) generates it:

```bash
python3 tools/gen_ota_metadata.py --slot-image build/gd32-bridge-slot-a.bin --out ota-meta-rec0.bin
```

flash the result to `0x08008000` (`OTA_META_REC0`) alongside the
bootloader (`0x08000000`) and the slot-A image (`0x0800A000`); without
it the bootloader idles in its recovery loop.  The full Path-A wire
contract is
[`docs/gd32-bridge-protocol.md` (alp-sdk)](https://github.com/alplabai/alp-sdk/blob/main/docs/gd32-bridge-protocol.md) §10.

Validated on silicon 2026-06-04 (bench, protocol v0.6) for the A→B
update + rollback direction only — B→A has **not** been exercised.
Still HIL-gated: a bad bootloader bricks the part, and this HW
revision's recovery paths (prebuilt release images, external SWD
probe, host-driven SWD from the V2N, OTA) are in
[`docs/RECOVERY.md`](docs/RECOVERY.md); no toolchain is needed.

Development flashing uses an external SWD probe on `GD32_SWDIO` /
`GD32_SWCLK` (J-Link, ST-Link, OpenOCD).

> **Status:** Both backends build clean.  The gd32 backend drives the
> real peripheral HAL (per-peripheral TUs under `hal/gd32/`), the
> **SPI1 + I2C0 slave transports** (`hal/transport_hw_gd32.c`), and
> the **OTA Path-A state machine** (`src/ota.c` + `hal/fmc_ota.c` —
> silicon-validated 2026-06-04 for A→B update + rollback; B→A not yet
> exercised; armed only with `BRIDGE_OTA_PARTITIONED`).  The fw
> v0.2.3–v0.2.7 campaign cleared the soak-quarantined HAL defects
> (`pwm_capture`, `adc_stream`,
> `qenc`, `tmu` — silicon-validated; the analog subsystem additionally
> needed the v0.2.6 internal-VREF bring-up).  The ADC DSP-chain runtime
> dispatch (FIR/IIR via the FAC, FFT via `CMD_ADC_SPECTRUM_READ`) is
> wired in `hal/gd32/adc_stream.c`; the chain pool and `chain_bind`
> capability validation (#69, #70) live in the vendor-header-free
> `hal/gd32/adc_dsp_chain.c`, which a host suite links directly
> (`tests/unit/adc_dsp/`).  The stub backend stays HW-free for host
> protocol round-trip tests.

## SPI fast re-init (gh#165)

At CS rising the handler used to pulse `RCU_SPI1RST` on every transaction
(~28 us floor): the GD32G5x3 SPI has no FIFO flush bit and nothing documents
discarding stale TX FIFO bytes (User Manual Rev1.3).  With `BRIDGE_SPI_FAST_REINIT`
(CMake option, default **OFF**) the reset is skipped when `SPI_STAT`, read after
the RX drain, shows TXLVL==00, TRANS==0, RXLVL==00 and no CRCERR / CONFERR /
RXORERR / FERR **and** the master clocked the whole armed TX reply with the TX
DMA drained (TXLVL counts the FIFO only, not the shift register: a reply read
one byte short leaves a stale byte there with TXLVL==0, TRANS==0);
BYTEN / DMAREN / DMATEN / SPIEN are untouched by a skipped reset, so only the existing RX re-arm follows.  Anything else, and the DMA
quiesce-timeout / DMA-error / overrun exits, take the unchanged full reset.
`-DBRIDGE_SPI_FAST_REINIT=ON` opts in; the default (OFF) is the always-reset path the link was silicon-validated with.  SWD-readable counters:
`bridge_spi_reinit_stats.fast` / `.slow` (RAM, `hal/gd32/spi_fast_reinit.h`;
the three fault exits are not counted).

Host tests (`tests/unit/transport_hw_cs_exti`) model the reset as the only
thing that empties the TX path (shift register + FIFO + DMA) and prove, for
every armed-length / clocked-length pair including clocked == armed-1, that no
stale TX byte survives the handler and that the fast path is taken exactly
when the master clocked the whole armed reply.  They cannot prove silicon
behaviour: the ON setting is **unvalidated on hardware until the plan
below passes**; the default stays OFF until it does.

### Bench plan (not yet run)

Build the partitioned gd32 image with `-DBRIDGE_TIMING_STATS=ON`, once with
`-DBRIDGE_SPI_FAST_REINIT=OFF` (baseline) and once with `=ON`, same host, same
clock.

1. **Per-transaction floor.**  PING and a maximum-length-reply read loop, >=10k
   transactions each; record the minimum and p99 CS-rising-to-reply-staged and
   host round-trip (`bridge_timing_stats`, docs/timing-stats.md) for both
   builds.  Expect the ON floor ~28 us lower; report both.
2. **Soak.**  20 rows clean, same matrix as the issue's existing soak, on the ON
   build.  Any CRC / `STATUS_IO` mismatch that the OFF build does
   not show fails the change.
3. **linkbench.**  ~105k frames with zero errors on the ON build, including
   mixed request/reply lengths, a reply read directly after a request whose
   staged reply was never read (the stale-TX hazard), a reply read exactly one
   byte short (armed_len-1 clocked) followed by a full read.  Record the `bridge_spi_reinit_stats` ratio for the short-read step
   separately: every short read must count as `slow`.
4. **Counters.**  Over SWD read `bridge_spi_reinit_stats` after each run:
   expect `fast` to dominate; a large `slow` share means the fast path is
   rarely eligible and the win is smaller than hoped.  Record the ratio.
5. **Verdict.**  Zero errors and a measured floor reduction -> flip the default to ON in a separate change.
   Any error -> stays OFF, and attach the failing frame + `SPI_STAT` at CS
   rising.

## Protocol majorset

The firmware ships with a build-time `PROTOCOL_VERSION_MAJOR`
constant in [`src/protocol.h`](src/protocol.h).  Bumping the major
breaks every host that has not been rebuilt against the matching
[`<alp/chips/gd32g553.h>`](https://github.com/alplabai/alp-sdk/blob/main/include/alp/chips/gd32g553.h) -- treat
it as a wire-incompatible change and stage carefully.

## Boot config (`CMD_BOOT_CONFIG` 0x42, protocol 0.14.1)

A persistent flags word in two A/B record pages: `OTA_CONFIG_REC0`
`0x08076000` and `OTA_CONFIG_REC1` `0x08076800` ([`src/ota_layout.h`](src/ota_layout.h)).
Request `op:u8 flags:u32` (op 0 = GET, op 1 = SET); reply `flags:u32`, the stored
value. Bit0 drives PD11 (E1M IO29 `SDIO_MUX_EN`) high at boot, holding the EVK
microSD mux off. SET is queued and committed from the main loop, takes effect
at the next GD32 reset, and answers `BUSY` during an OTA session or erase walk
(a rejected BEGIN's walk included) or while another SET is queued. Allowed on
SPI and I2C. Handler: [`src/boot_config.c`](src/boot_config.c),
`handle_boot_config()` in [`src/protocol.c`](src/protocol.c).

* **Mass erase clears the flag.** A full-flash mass erase wipes both record pages,
  so the SD-out hold is off afterwards; re-SET it.
* **SET is `NOSUPPORT` from slot B (bank 1) or with `OBCTL.DBS = 0`**, and on a
  build without the FMC HAL. On slot B the flag can only be changed after an OTA
  back to slot A. This is a field limitation.
* **The hold is applied by the application's `bridge_hw_init()`, not the
  bootloader.** PD11 is undriven, and the SD mux may re-enable, during every
  GD32-only reset (watchdog, OTA commit, host reset) until the application
  has run `bridge_hw_init()` again.
* **Versioning exception.** A new opcode is normally a MINOR bump. 0x42 ships as
  a PATCH bump (0.14.1) because 0.15 is taken by the unreleased #333 line.
  Hosts must detect 0x42 by `NOSUPPORT` (a firmware without it answers
  `NOSUPPORT` to the unknown opcode), not by the version.

Wire doc: alp-sdk `docs/gd32-bridge-protocol.md`.

## Protocol v0.15 (negotiated)

`GET_VERSION` reports `0.17.0` (0.16 = v0.15 plus GPIO bits 21/22, E1M IO15/IO26; 0.17 = 0.16 plus GPIO bits 23..26, CAM_EN_LDO0..3, and the I2C3 master proxy, see below). The full design -- wire layouts, the grant
algorithm, the ATTN pin rules -- is
[`docs/protocol-v0.15-design.md`](docs/protocol-v0.15-design.md); the points a
firmware reader needs:

* **Everything new is opt-in per link.** The 6-byte form of `CMD_LINK_FEATURES`
  (`want:u32`, `max_payload_req:u16`; 10-byte reply `granted`, `supported`,
  `max_payload`) negotiates `STATUS_SEQ`, `BIG_FRAME`, `ATTN`, `ADC_STREAM2` and
  `BATCH` on the SPI link. The legacy 1-byte form still keeps only `STATUS_SEQ`
  and clears the rest, so an un-negotiated SPI link is byte-identical to v0.14
  in both directions.
* **`BIG_FRAME`** lifts the payload ceiling to at most 252 bytes (a 256-byte SPI
  frame) for exactly two things: `CMD_BATCH` (`0x04`) requests and replies, and
  `CMD_ADC_STREAM_READ2` (`0x3C`) replies. Every other opcode -- OTA
  `0xF0..0xFF` included -- keeps the 65-byte limit, which
  `src/transport_spi.c` enforces after the CRC check. `OTA_CHUNK_MAX` stays 56
  (asserted in `src/ota.c`).
* **`ATTN`** is a level on GD32 `PA14` (`P71` on the RZ/V2N): high means a reply
  is armed or a watermark event is pending. `PA14` is also SWCLK, so the
  firmware drives it only while `ATTN` is in the link's feature word, never
  while a debugger is attached (`DHCSR.C_DEBUGEN`), and never adds it to a GPIO
  lock mask. Any reset returns it to SWCLK. The drive points live in
  `hal/transport_hw_gd32.c`; the pin is `BRIDGE_ATTN_*` in
  [`hal/bridge_board_config.h`](hal/bridge_board_config.h).
* **`CMD_ADC_STREAM_BEGIN2` / `_READ2`** report the *realised* sample rate
  (`tick_hz / period_ticks`), refuse a rate whose conversion time does not fit
  the pacing period, size the ring for at least a 5 ms lap at the realised rate (at least `2 x watermark`, so the granted watermark can exceed the requested one), and report overrun as
  `dropped` on an `OK` reply (never `BUSY`) with a `first_index` delivered
  index; `dropped = 0xFFFFFFFF` means a gap of unknown length. The
  vendor-header-free arithmetic is `hal/gd32/adc_stream2.c`, host-tested in
  `tests/unit/adc_stream2/`.
* **`CMD_BATCH`** runs up to 16 allow-listed operations through the same
  handlers as standalone requests, validates the whole request before executing
  anything, and stops at the first non-`OK` sub-status.
* **The one unconditional change is the I2C opcode allow-list**: the I2C link
  carries only `0x00..0x03`, `0x10`, `0x11`, `0x20`, `0x21` (PWM_SET/GET, v0.17), `0x41`,
  `0x42` (`BOOT_CONFIG`), `0x81`, `0xA0..0xA2` (`I2CM_*`, I2C only) and `0xF0..0xFF`;
  every other opcode answers an empty `STATUS_NOSUPPORT` and never reaches its
  handler. `bridge_i2c_denied_count` / `bridge_i2c_denied_last_cmd` (SWD-readable)
  record the refusals. SPI is unrestricted except that the `I2CM_*` opcodes
  (`0xA0..0xA2`) answer `STATUS_NOSUPPORT` on SPI.

The cost: `.bss` grows by about 1 KB (256-byte SPI buffers, a 252-byte static
reply scratch in place of a 65-byte stack buffer), and `BRIDGE_SPI_DMA_BUF_LEN`
is 260. Bench items that remain open are in
[`docs/BENCH.md`](docs/BENCH.md) Phase 11.

## Low-power modes (`CMD_POWER_MODE_SET`, `0x28`, SPI only)

Request: `mode:u8 flags:u8 wake_bitmap:u32 wake_after_ms:u32`, empty reply.
`flags` was reserved padding, so a host that predates it sends 0 and nothing
changes for it. Policy lives in `hal/gd32/power_policy.h` (vendor-free,
host-tested in `tests/unit/power_wake/`); the entry/wake sequence is
`hal/gd32/power.c`.

| Mode | What runs | Wake | Notes |
|---|---|---|---|
| 0 RUN | everything | | Also cancels a latched, not yet executed mode 2/3 request and stops its RTC timer. |
| 1 SLEEP | clocks and peripherals; CPU in `WFI` | any interrupt | Already the idle state of `main()`; never refused, ADC/PWM/DAC/OTA keep running. Only `entries[1]` is countable. |
| 2 DEEP_SLEEP | RAM and registers kept, core + PLL/IRC8M gated | SPI CS falling (EXTI 8), I2C address match (flag `WAKE_I2C`, EXTI 31 unconfirmed, timed requests only), RTC timer (EXTI 19) | Executed at base level once the host has read the reply out (SPI; waits up to 500 ms of wall time (DWT-measured), then the request is dropped and counted in `refused_late`). Resumes in place; the PLL (`system_clock_216m_irc8m` configuration) is re-locked before any handler runs. |
| 3 STANDBY | nothing; SRAM lost | NRST, RTC timer (no WKUP pad is free on this SoM) | The wake is a reset: re-handshake, all link features cleared (design F5). |

* **Refusals (`STATUS_BUSY`)** for modes 2 and 3 while an ADC stream, a PWM
  output or input-capture claim, a driven DAC output, an OTA session (BEGIN to
  COMMIT/ABORT, or an erase running) or an unconfirmed trial / boot-config
  commit is live. Refused before any hardware is touched and counted in
  `refused_busy`. A request that was accepted and then overtaken by such
  activity before the entry is dropped (`refused_late`); the host sees the
  feature's own reply, not an error. Encoders (TIMER1..4 in quadrature mode)
  are not gated: their counters keep their value but do not count in Deep-sleep.
* **Bounded sleep.** Modes 2 and 3 always need a timer (`wake_after_ms > 0`
  or the RTC/TIMER bit), else `STATUS_INVAL`. `WAKE_I2C` only adds an early
  wake on a BRD_I2C address match; an **untimed** `WAKE_I2C` request is refused
  with `STATUS_OUT_OF_RANGE` until the I2C0 wake line is bench-proven. A timer
  the watchdog would cut short (FWDGT counting through the mode, > 300 ms) is
  `STATUS_OUT_OF_RANGE` too. `flags` other than `WAKE_I2C`, or any flag on mode
  0/1/3, answers `STATUS_INVAL`. Mode 0 and mode 1 both cancel a latched mode
  2/3 request.
* **`WAKE_I2C`.** WUEN only works with the I2C0 kernel clock on IRC8M (APB1 is
  gated in Deep-sleep), so while it is armed I2C0 runs from CK_IRC8M (8 MHz,
  timing re-derived by `bridge_transport_i2c_hw_init()`) and EXTI line 31 is
  armed (rising, interrupt, like line 19); SCL is stretched until the CPU is
  back, so the transaction that woke the part completes. After the wake the
  line is disabled and, once I2C0 is idle, the base-level tick puts it back on
  APB1. **The EXTI line number is UNCONFIRMED**: the vendor header names NVIC
  IRQ 31 (`I2C0_EV_WKUP`) but carries no EXTI line table, and the UM table
  (the one that puts the RTC wakeup on line 19) was not reachable when this
  was written. Bench item: confirm the line and that it is configurable.
  POWER_MODE_SET is not on the I2C opcode allow-list, so the request itself is
  always SPI. A firmware that predates `flags` ignores byte 1; that is benign
  because it still demands a timer, so the timer wakes it (CS also does).
* **Link state.** SRAM is retained in Deep-sleep, so `STATUS_SEQ` and the
  negotiated features survive. ATTN is driven low when an accepted transition
  starts and stays low until the next CS edge; no stream can be live in modes
  2/3 so nothing is lost, and in SLEEP the first CS edge re-evaluates it.
* **Host retry rule.** A CS wake ends on IRC8M: the frame clocked during the
  waking transaction is lost (it fails the CRC and is never executed). After a
  mode-2 request the host (alp-sdk) sends a PING to wake the part, waits the
  wake latency (default 2 ms, covers the PLL relock), sends a RUN
  (`POWER_MODE_SET` mode 0), and retries up to `wake_retries` (default 2, so 3
  attempts) on `ALP_ERR_IO` / timeout. All opcodes are safe to resend in that
  case because a lost frame never reached its handler.
* **Protocol version.** The `flags` byte, `STATUS_BUSY` refusals,
  `STATUS_OUT_OF_RANGE` and the RUN / SLEEP cancel semantics described here
  ship as part of protocol 0.17 together with the 0.15 to 0.17 stack
  (`PROTOCOL_VERSION_MINOR` is not bumped by this change). A host gates them on
  `GET_VERSION` minor >= 17.
* **Gated activity.** At request time modes 2/3 answer `BUSY` while an I2C3
  proxy (i2cm) job is in flight (a weak `bridge_hw_i2cm_busy()` defaults to
  idle until the proxy lands); RUN and SLEEP are never refused for it. Once a
  request has been accepted, a job still running at entry time does NOT drop
  it: the entry keeps waiting (jobs are bounded, <= 30 ms) like the reply-read
  wait, under the same 500 ms DWT bound, and is abandoned (`refused_late`) only
  if the bound expires. The entry also waits for the reply to be read out on
  either link: SPI until CS rises, I2C until the STOP that ends the reply read.
  The Linux `gpio-gd32-bridge` driver's 1 Hz `GPIO_WRITE` replay starts a new
  I2C transaction, which abandons any unread staged I2C reply, so in practice an
  unread I2C reply rarely holds the entry for the full 500 ms. This is intended:
  an abandoned reply is never read.
* **DAC limitation.** There is no DAC disable opcode and `DAC_SET` 0 mV is
  clamped to the buffer's 200 mV floor (the output is still driven), so a
  channel stays "driven" until reset and mode 2/3 answers `BUSY` from then on.
* **Diagnostics (SWD).** `bridge_power_diag` (`power_policy.h`): `entries[4]`,
  `wakes[4]` (mode 2 only), `refused_busy`, `refused_late`, `last_mode`,
  `last_wake_source` (1 CS, 2 I2C, 3 RTC, 4 other), `last_wake_pd0` (raw
  EXTI_PD0), `last_wake_restore_cyc` (DWT cycles from the `WFI` return to the
  clock and I2C restored, counted partly on IRC8M), `i2c_wake_armed`. It lives in
  SRAM, so a Standby wake zeroes it; the cause is in the reset-reason report (`CMD_RESET_REASON`).

### Bench plan (E1M-V2M103, R&D unit 0008)

1. **Current per mode.** The PSU CH1 reading is the whole module, not the GD32,
   so it only shows a step; measure the GD32 itself at its VDD decoupling /
   supply test point if the carrier exposes one (name it in the log), else
   report the module delta between RUN, SLEEP and mode 2/3 with the A55/M33
   quiescent. Repeat each mode with `WAKE_I2C` set and clear, and with and
   without the RTC timer.
2. **Wake latency.** Scope PA8 (CS, SPI) and the first valid reply edge; for
   I2C scope SCL/SDA (BRD_I2C, address `0x70`) from the address byte to the ACK.
   Cross-check against `last_wake_restore_cyc` and `last_wake_source` read over
   SWD. Record the host wake pulse + wait that makes the first real frame pass.
3. **Soak.** Loop 1000 times: `POWER_MODE_SET(2, ...)`, wait, wake by CS (and a
   second pass by I2C `GET_VERSION`), then a CRC-checked `GET_VERSION` and a
   `GPIO_READ`; require `entries[2] == wakes[2]`, no `ALP_ERR_IO` after the
   retry rule, `STATUS_SEQ` still advancing, and `bridge_core_clock_matches`
   true after every wake. Add 100 mode-3 cycles with an RTC wake and require a
   clean re-handshake each time.
4. **Refusals on silicon.** With an ADC stream running, mode 2 must answer
   `BUSY` and the stream must continue unbroken; same for a PWM channel, a DAC
   output and an open OTA session.

## GPIO + PWM channel maps

The wire-side **logical** ids that the protocol uses do **not**
match GD32 silicon pad indices.  `src/protocol.c` passes channel ids
to the HAL untranslated; all pad translation happens in the gd32
backend, in [`hal/gd32/gpio.c`](hal/gd32/gpio.c) (`gpio_pad_map[]`)
and [`hal/gd32/pwm.c`](hal/gd32/pwm.c) (`pwm_channels[]`), with the
ADC and encoder maps in `hal/gd32/adc.c` (`adc_channels_map[]`) and
`hal/gd32/qenc.c` (`qenc_map[]`); all four are declared `extern` in
`hal/gd32/gd32_common.h`.  Sourced from
[`metadata/e1m_modules/v2n/gd32-io-mcu-map.tsv` (alp-sdk)](https://github.com/alplabai/alp-sdk/blob/main/metadata/e1m_modules/v2n/gd32-io-mcu-map.tsv).
Host code reaches a channel by its logical id; the firmware
translates internally.

`CMD_PWM_SET` (`0x20`, payload `ch(1) pad(1) period_ns(4 LE) duty_ns(4 LE)`)
with `period_ns == 0` is **STOP**: the pad is driven to its idle low level
and the channel's claim on its timer (TIMER0: PWM0..3, TIMER7: PWM4..7) is
released, so `PWM_SINGLE_PULSE` on a sibling works again without a GD32
reset.  `duty_ns` must be 0 for a stop (`STATUS_INVAL` otherwise).  The
shared auto-reload is left unchanged.  This needs no protocol minor bump:
firmware before this change answers period 0 with `STATUS_OUT_OF_RANGE`.

`gpio_pad_map[]` is 27 entries: 20 E1M IO pads (bits 0-17, 21, 22) plus seven
sideband bits (18, 19, 20, 23..26) that are not E1M pads at all -- the
camera LDO enables `CAM_EN_LDO0..3` (bits 23..26, described after the table) and `BT_REG_ON`
(GD32 `PE14`) and `WL_REG_ON` (GD32 `PE15`), the Murata
LBEE5HY2FY-922 Wi-Fi/BT module's power enables, and `CAN_STBY` (GD32
`PB13`), the shared standby line for the two on-module TCAN1044
CAN-FD transceivers (U15/U16). Unlike the E1M pads,
which boot INPUT, high-Z (no internal pull -- the carrier's own
pulls define the default; see the boot-loop comment in
[`hal/gd32/init.c`](hal/gd32/init.c)), these two boot **OUTPUT driven
LOW** (module off); the module has internal 50 k pull-downs on both,
so an input pad would leave the module's power state indeterminate.
Module power is host policy, not a firmware default: a host powers
the module by writing bits 18/19 high via `CMD_GPIO_WRITE`. `CAN_STBY`
instead boots **OUTPUT driven HIGH** (both transceivers held in
standby -- STB HIGH = standby, STB LOW = normal); a host takes the CAN
bus live by writing bit 20 low via `CMD_GPIO_WRITE`. This table
(source of truth: `gpio_pad_map[]` in
[`hal/gd32/gpio.c`](hal/gd32/gpio.c)) is the owner of the bit layout --
`docs/gd32-bridge-protocol.md` (alp-sdk) links back here instead of
repeating it:

| Bit | GD32 pad | Signal      |
|----:|----------|-------------|
|   0 | PB10     | E1M IO8     |
|   1 | PA7      | E1M IO9     |
|   2 | PA12     | E1M IO10    |
|   3 | PB0      | E1M IO11    |
|   4 | PC1      | E1M IO12    |
|   5 | PF1      | E1M IO13    |
|   6 | PB5      | E1M IO14    |
|   7 | PC0      | E1M IO16    |
|   8 | PC14     | E1M IO24    |
|   9 | PC15     | E1M IO25    |
|  10 | PB11     | E1M IO27    |
|  11 | PE9      | E1M IO28    |
|  12 | PD11     | E1M IO29    |
|  13 | PD10     | E1M IO30    |
|  14 | PE12     | E1M IO31    |
|  15 | PD2      | E1M IO32    |
|  16 | PD8      | E1M IO34    |
|  17 | PD1      | E1M IO35    |
|  18 | PE14     | BT_REG_ON   |
|  19 | PE15     | WL_REG_ON   |
|  20 | PB13     | CAN_STBY    |
|  21 | PB4      | E1M IO15    |
|  22 | PC2      | E1M IO26    |
|  23 | PC3      | CAM_EN_LDO0 |
|  24 | PE8      | CAM_EN_LDO1 |
|  25 | PE7      | CAM_EN_LDO2 |
|  26 | PE10     | CAM_EN_LDO3 |

Bit 21 (`PB4`) is believed to be the JTAG NJTRST pin at reset (AF mode with
a pull-up), so `bridge_hw_init` parks it analog / no pull at boot; debug
access on this board is believed to be SWD only. TODO(unverified): no User
Manual or datasheet page is cited for either claim yet; confirm by reading
GPIOB CTL/PUD before and after init over SWD.

Bits 8/9 (`PC14`/`PC15`, E1M IO24/IO25) are not ordinary pads: they are
supplied through the backup-domain power switch together with SE_RST
(`PC13`, the OPTIGA Trust M reset line), sharing a typical 3 mA source
budget, capped at 2 MHz output toggle rate with a 30 pF max load
(GD32G553xx Datasheet Rev2.0 p.130 Table 4-29 footnote 2; GD32G553 User
Manual Rev1.2 p.133 §3.3.1). `GPIO_OSPEED_12MHZ` is already the slowest
speed class the part offers, so the 2 MHz cap cannot be met by a
firmware register change -- the host must not toggle IO24/IO25 faster
than 2 MHz or load them beyond 30 pF, and current drawn through them
competes with the milliamps holding SE_RST released. A carrier or host
that ignores this budget can sag SE_RST below the OPTIGA's released
threshold without either side seeing why.

Any GD32 reset (WDT, fault, OTA A/B swap, SE reset) drops both REG_ON
lines low and drives CAN_STBY high again -- the boot-time defaults in
[`hal/gd32/init.c`](hal/gd32/init.c) apply on every reset, not just
cold power-on, so the Wi-Fi/BT module gets power-cycled and the CAN
bus goes back to standby along with it. The host must re-assert bits
18/19/20 after any GD32 reset; `CMD_RESET_REASON` is how a host
detects one happened. Firmware v0.10 and earlier silently ignore
writes to bits 18/19 and still return `STATUS_OK` (bits did not exist
yet); firmware v0.12 and earlier do the same for bit 20. A host
relying on bits 18/19 must require `PROTOCOL_VERSION_MINOR >= 11`,
and on bit 20 must require `PROTOCOL_VERSION_MINOR >= 13` (both via
`GET_VERSION`), before trusting that the write actually took effect.
Bits 21/22 (E1M IO15/IO26) need `PROTOCOL_VERSION_MINOR >= 16` (0.15
firmware lacks them); older firmware ignores them and still returns
`STATUS_OK`. Like the other E1M pads they have no boot-time drive; the first
host read promotes them to a floating input (no pull) and the first write
drives them. `PC14` (bit 8) is untouched and `LXTAL` stays disabled.

Bits 23..26 (`CAM_EN_LDO0..3`, GD32 `PC3`, `PE8`, `PE7`, `PE10`) are the
camera LDO enables (SoM 2625-R2) -- sideband,
not E1M pads. They are **output-only** and boot **OUTPUT driven LOW** (LDOs
off), like the REG_ON lines: a host powers a camera rail by writing the bit
high via `CMD_GPIO_WRITE`, and a read reports the measured pad level without
ever demoting the pad to input. As with bits 18..20, any GD32 reset puts them
back to LOW, so the host must re-assert them after `CMD_RESET_REASON` reports a
reset. A host relying on bits 23..26 must require
`PROTOCOL_VERSION_MINOR >= 17`; 0.16 firmware ignores them and still returns
`STATUS_OK`. `PC14` is unused on SoM 2625-R2 (next revision) and is **not**
added.

## I2C3 master proxy (protocol 0.17)

The E1M-X I2C3 bus = GD32 I2C2 peripheral (`PC8` = SCL, pad A24; `PC9` = SDA,
pad A23, both AF8; the E1M-X numbers the bus from 3, the GD32 from 0; SoM
2625-R2, no SoM pull-ups -- the carrier / module provides them) is
exposed to the Linux host as a master over three opcodes, **I2C link only**
(BRD_I2C `0x70`, 65 B payload; `STATUS_NOSUPPORT` on SPI, never in
`CMD_BATCH`). All three need `PROTOCOL_VERSION_MINOR >= 17`.

| Opcode | Request | Reply |
|-------:|---------|-------|
| `0xA0` `I2CM_CONFIG` | `bus_khz:u16` -- `100` or `400`; `0` releases `PC8`/`PC9` to hi-Z | empty |
| `0xA1` `I2CM_XFER`   | `tag:u8 addr7:u8 flags:u8(=0) wlen:u8(<=60) rlen:u8(<=62) wdata[wlen]` | empty |
| `0xA2` `I2CM_RESULT` | empty | `tag:u8 result:u8 nread:u8 rdata[nread]` |

* `CONFIG` runs the 9-clock bus recovery, then takes the pads. Any other speed
  is `STATUS_INVAL`; the stub HAL answers `STATUS_NOSUPPORT`; `STATUS_BUSY`
  while a job runs. The pads stay hi-Z until the first `CONFIG`, and are
  released again (proxy "unconfigured") after a Deep-sleep wake.
* `XFER` only validates and queues: `STATUS_OK` queued, `STATUS_BUSY` a job is
  queued or running, `STATUS_NOT_READY` no `CONFIG` yet. `wlen > 0 && rlen > 0`
  is `S W.. Sr R.. P`; write only; read only; `wlen = rlen = 0` is a quick
  write probe. A new `XFER` discards an uncollected result.
* `RESULT`: `STATUS_BUSY` (empty) while the job runs, `STATUS_NOT_READY` if no
  job ran since `CONFIG`, otherwise `STATUS_OK` with the payload above. The
  result stays readable until the next `XFER` / `CONFIG`, so a lost read can
  be repeated. A Deep-sleep wake leaves the proxy unconfigured, so an
  uncollected result is lost across a sleep (`RESULT` then answers
  `STATUS_NOT_READY`): collect it before requesting Deep-sleep, and send
  `CONFIG` again after the wake. The outer `STATUS` keeps its generic meaning; the bus outcome
  is `result`: `0` OK, `1` NACK_ADDR (-ENXIO), `2` NACK_DATA (-EIO),
  `3` ARB_LOST (-EAGAIN), `4` BUS_ERROR (-EIO), `5` TIMEOUT (-ETIMEDOUT),
  `6` BUS_STUCK (-EBUSY).
* The transfer runs at base level from `bridge_hw_tick()` (like
  `ota_erase_tick()`), polled, no DMA: ~10 ms SCL-low timeout, 20 ms job
  deadline. After a failed job the driver recovers the bus (up to 9 SCL pulses
  at ~100 kHz on `PC8` as open-drain GPIO, a STOP, back to the I2C alternate
  function); `PC9` still low afterwards is `BUS_STUCK`. `POWER_MODE_SET`
  answers `STATUS_BUSY` while a job is queued or running.
* Layout: `hal/gd32/i2cm_core.[ch]` (vendor-header-free job state machine,
  host-tested in `tests/unit/i2cm/`) and `hal/gd32/i2cm.c` (the polled I2C2
  register driver).

Pin routing: GD32G553xx Datasheet Rev1.5, pin alternate-function table: PC8
AF8 = I2C2_SCL, PC9 AF8 = I2C2_SDA (cross-check: vendor
Examples/I2C/I2C_EEPROM/i2c.h, GD32G533 branch: I2C2 on PC8/PC9, `GPIO_AF_8`).
`BRIDGE_I2CM_GPIO_AF` in [`hal/bridge_board_config.h`](hal/bridge_board_config.h)
defaults to `GPIO_AF_8` and can be overridden at build time. Run on silicon
(V2M103): CONFIG ok, NACK on absent addresses, AF/open-drain/clocks verified
by register dump. The SCL high/low times (`I2CM_SCL*_NS_*` in `hal/gd32/i2cm_core.c`)
are sized so `fSCL` never exceeds 100/400 kHz even with zero rise time, while
staying at or above the I2C-bus spec minimums; trim them from a scope capture
on the carrier.

**Pull-ups.** The I2C3 net has NO pull-ups on the SoM and none on the carrier
I2C3 segment, so with no pull `PC8`/`PC9` float low (I2C2 `TIMEOUT` /
`BUS_STUCK`). Production needs external pull-ups (module or carrier). As a
bench fallback only, `-DBRIDGE_I2CM_INTERNAL_PULLUP=ON` (default OFF) selects
`GPIO_PUPD_PULLUP` (~40 kOhm internal) on both pads in `pads_af()` /
`pads_gpio_od()`; that is too weak for 400 kHz or long cables and must not
ship.

## Cross-link

* Protocol wire spec: [`docs/gd32-bridge-protocol.md` (alp-sdk)](https://github.com/alplabai/alp-sdk/blob/main/docs/gd32-bridge-protocol.md).
* Host-side driver public API: [`include/alp/chips/gd32g553.h` (alp-sdk)](https://github.com/alplabai/alp-sdk/blob/main/include/alp/chips/gd32g553.h).
* Host-side driver implementation: [`chips/gd32g553/gd32g553.c` (alp-sdk)](https://github.com/alplabai/alp-sdk/blob/main/chips/gd32g553/gd32g553.c).
* GD32 pad map: [`metadata/e1m_modules/v2n/gd32-io-mcu-map.tsv` (alp-sdk)](https://github.com/alplabai/alp-sdk/blob/main/metadata/e1m_modules/v2n/gd32-io-mcu-map.tsv).
