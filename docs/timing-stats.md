# Timing stats (opt-in, issues #104 and #353)

Configure with `-DBRIDGE_TIMING_STATS=ON` (default OFF; OFF adds no code or
data, the image is byte-identical to a build without the feature).  The DWT
cycle counter is enabled by `bridge_hw_init()` and sampled around one SPI
transaction, and (gd32 backend) around the per-sample loops of the ADC DSP pump
and of `CMD_ADC_STREAM_READ2`.  The results live in the RAM symbol
`bridge_timing_stats`, read over SWD.

Only transactions that pass the request CRC and reach `protocol_dispatch()` are
recorded (drains, malformed and CRC-failing frames are not).  I2C is not
instrumented, and the ADC counters below are SPI-only too: the I2C link refuses
`CMD_ADC_STREAM_BEGIN2`/`READ2` and the DSP-chain opcodes (`i2c_opcode_allowed()`
in `src/protocol.c`), so `adc_read2_sample` is only written from the SPI CS EXTI
path (a plain READ2 or one inside a `CMD_BATCH`), and `adc_pump_sample` only
records for a chain bound over SPI.
Reset the measurement by writing zeros over offsets `0x08..0x6B` only (100
bytes; keep `magic`/`layout` so a later read still proves the struct is
initialised).  `count == 0` means no sample; `timing_stats_init()` clears the
whole struct and stamps the header at boot.

`CMD_ADC_READ` on the SPI link is a **deferred** command: `protocol_dispatch()`
only arms the conversion burst and returns, and the burst's DMA-complete
interrupt stages the reply later.  Such a transaction is therefore **not
recorded** (no `reply_stage`/`total` sample is taken, because there is no staged
reply at the end of the CS-release branch), and the conversion and staging time
is not in any stat.  For the interval from the request's CS release to the reply
being armed, measure on the wire instead.  Every other opcode is unchanged.

## Layout (`bridge_timing_stats_t`, 108 bytes, little-endian, no padding)

| Offset | Field | Meaning |
|--------|-------|---------|
| 0x00 | `magic` | `0x41545354` once initialised |
| 0x04 | `layout` | `2` (layout 1 was the first 76 bytes; layout 2 appends, offsets below 0x4C are unchanged) |
| 0x08 | `req_crc` | cycles for the request CRC-16 check |
| 0x18 | `dispatch` | cycles in `protocol_dispatch()` |
| 0x28 | `reply_stage` | cycles in `stage_reply()` (copy + reply CRC) |
| 0x38 | `total` | cycles from CS-release branch entry (in the CS EXTI handler) to reply staged |
| 0x48 | `cmd_last` | opcode of the most recent recorded request |
| 0x4C | `adc_pump_sample` | cycles per sample of one FIR/IIR DSP pump batch: the FAC feed/drain loop of `adc_dsp_pump_stream()` (at most `ADC_DSP_PUMP_LOCK_BATCH` = 8 samples), divided by the samples it consumed |
| 0x5C | `adc_read2_sample` | cycles per sample of one `CMD_ADC_STREAM_READ2` copy loop (raw ring or processed ring), divided by the samples it delivered |

The two ADC stats record one entry per batch or read, not per sample; a batch
or read that handled no samples records nothing.  The division truncates.  The
pump runs at base level (`bridge_hw_tick()`), so an interrupt landing inside a
batch inflates that entry: read `min` for the loop's own cost and `max` for the
preempted worst case.  READ2 runs inside the SPI CS EXTI handler (priority 1),
which the I2C (2), ADC lap (3) and SysTick (lowest) interrupts cannot
preempt; the ADC burst interrupt shares priority 1, so it cannot either.  Only
`RTC_WKUP` (pre-emption priority 0, enabled while a timed wake is armed,
`hal/gd32/power.c`; its handler only clears two flags) and faults can land
inside the bracket.  The bracket
excludes the claim/commit critical sections and the backlog accounting around
the loop, so it measures exactly the per-sample code.

Each stat (`timing_stat_t`, 16 bytes) is four u32: `+0 count`, `+4 last`,
`+8 min`, `+12 max`, all in DWT cycles.  Cycles / `SystemCoreClock` (216 MHz on the IRC8M PLL; read the live value, see README "System clock")
gives seconds: 216 cycles = 1 us.

`total` starts at the CS-release branch of the CS EXTI handler (after the EXTI
pending and NSS reads; exception latency is not counted) (`hal/transport_hw_gd32.c`), so it includes DMA quiesce, the SPI
reset/re-init and the byte copy, and ends when `stage_reply()` returns.  The
short loop that copies the reply into the TX DMA buffer and arms TX (<= 69 B)
follows and is not included.  The 32-bit counter wraps every ~19.9 s; deltas are
wrap-safe for any single stage.

## Bench frames (SPI, CRC-16/CCITT-FALSE, lo-byte first on the wire)

Request frame is `SOF(A5) | CMD | PAYLOAD | CRC_lo CRC_hi`; the reply is read on
the next CS assertion.  Both opcodes below leave flash untouched.

| Purpose | Request frame (hex) | Reply frame |
|---------|---------------------|-------------|
| `GET_VERSION` (0x01) | `A5 01 A5 EF` | `A5 00 <maj min patch> CRC` |
| `ADC_STREAM_BEGIN` (0x33): stream 0, channel 0, pad 0, 10 Hz | `A5 33 00 00 00 0A 00 00 00 F2 91` | `A5 00 CRC` |
| `ADC_STREAM_READ` (0x34): stream 0, 32 samples (max reply) | `A5 34 00 20 F4 EF` | `A5 00 <got> <32 x u16 LE mV> CRC` = 69 B |
| `ADC_STREAM_END` (0x35): stream 0 | `A5 35 00 90 60` | `A5 00 CRC` |

`ADC_STREAM_READ` with 32 samples is the largest reply the bridge produces
(`GD32_BRIDGE_MAX_PAYLOAD_BYTES` = 65), so it bounds `reply_stage`.  It needs a
begun stream (an un-begun stream answers `STATUS_INVAL` with no payload, which
would measure an early-out), hence the BEGIN first and END last.  BEGIN at 10 Hz on purpose: the ring holds
1024 samples, so it covers about 100 s at 10 Hz but only about 1 s at 1000 Hz, and
a longer gap between reads would overrun it; an overrun makes the read answer a
status-only `STATUS_BUSY` frame, which would pull the reply timings down.  Check
that the reply status byte (byte 1) is `0x00` on every read.  The request
frames are short (4 to 11 B), so `req_crc` reflects a small request.  Do not use
`OTA_WRITE_CHUNK` (0xF1) for this: it needs `OTA_BEGIN`, which erases the
inactive (fallback) slot, and flash programming swallows CS edges.

## Bench frames for the ADC counters (SPI only)

Both ADC counters need an **SPI** host.  On I2C every opcode below answers
`STATUS_NOSUPPORT` (`i2c_opcode_allowed()` in `src/protocol.c`, pinned by
`test_v015_new_opcodes_are_denied_on_i2c`), and ADC_STREAM2 is never offered
there.  On the E1M-X EVK, V2N Linux reaches the GD32 only over BRD_I2C
(address `0x70`), so Linux cannot drive these counters.  The CM33 (the SPI
master on the SoM), or another SPI host wired to the bridge, has to send the
frames.  Linux can still read the results over SWD.

Same SPI framing as the table above: `SOF(A5) | CMD | PAYLOAD | CRC_lo CRC_hi`,
CRC-16/CCITT-FALSE over SOF..PAYLOAD.  The reply is `A5 | STATUS | PAYLOAD |
CRC` and is clocked out on the next CS assertion.  The frames were built with
`spi_frame()` from `tests/gen_protocol_vectors.py`, which also reproduces the
previous section's `GET_VERSION` (`A5 01 A5 EF`) and `ADC_STREAM_END` frames
byte for byte.  None of these opcodes drives a rail,
a reset line or a PWM, and none touches flash.

| Purpose | Request frame (hex) | Reply |
|---------|---------------------|-------|
| `LINK_FEATURES` (0x81), 6-byte form: want = ADC_STREAM2 (`0x00000008`), max_payload 65 | `A5 81 08 00 00 00 41 00 4E DF` | 14 B: status `0x00`, `granted` u32 LE at bytes 2..5 must have bit 3 (`0x08`) set |
| `ADC_STREAM_BEGIN2` (0x3B): stream 0, channel 0, pace timer, 100000 Hz, W=512 | `A5 3B 00 00 00 00 A0 86 01 00 00 02 00 00 C9 BD` | 21 B: status `0x00`, `ring_depth` u16 LE at bytes 17..18 = 1024 |
| `ADC_STREAM_READ2` (0x3C): stream 0, 28 samples (most a 65-byte payload holds) | `A5 3C 00 1C 8A B1` | up to 69 B: status `0x00`, `got` at byte 10 |
| `ADC_DSP_CHAIN_OPEN` (0x37) | `A5 37 30 B9` | 5 B: status `0x00`, chain id at byte 2 (the two frames below assume 0) |
| `ADC_DSP_STAGE_PUSH` (0x38): chain 0, stage 0, FIR, Q31, 1 tap = 0.5 | `A5 38 00 00 00 00 00 08 00 01 01 00 00 00 00 00 40 2A D1` | 4 B: status `0x00` |
| `ADC_DSP_CHAIN_BIND` (0x39): chain 0 to stream 0 | `A5 39 00 00 C7 89` | 4 B: status `0x00` |
| `ADC_STREAM_END` (0x35): stream 0 | `A5 35 00 90 60` | 4 B: status `0x00` |

The grant applies only to the link it was negotiated on, so send
`LINK_FEATURES` first, on the same SPI link.  Without the grant, BEGIN2 and
READ2 are refused.

The 6-byte `LINK_FEATURES` form **replaces** the link's whole feature word; it
does not add to it.  The frame above (`want = 0x08` only) assumes the SPI link
has no other client.  If the alp-sdk `gd32g553` driver is running on that link,
it has already negotiated STATUS_SEQ, BIG_FRAME and/or BATCH, and this frame
would drop them and break its session.  In that case, OR `0x08` into the
`want` word and `max_payload` the driver already sends, and rebuild the frame
with `spi_frame()`: the payload and the CRC both change.

- **`adc_read2_sample`, raw ring:** send LINK_FEATURES, BEGIN2, then a loop of
  READ2.
- **`adc_pump_sample`:** send LINK_FEATURES, BEGIN2, OPEN, PUSH, BIND, then the
  READ2 loop.  The base-level pump runs by itself once a chain is bound, and
  READ2 then also fills `adc_read2_sample` from the processed ring.

Reset the stats between the two runs.  If the host polls slower than 100 kHz
divided by 28 samples per read, READ2 skips the oldest samples and reports
them in `dropped`.  The per-sample figures are not affected, because each one
divides by the samples actually copied.
