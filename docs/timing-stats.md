# Timing stats (opt-in, issues #104 and #353)

Configure with `-DBRIDGE_TIMING_STATS=ON` (default OFF; OFF adds no code or
data, the image is byte-identical to a build without the feature).  The DWT
cycle counter is enabled by `bridge_hw_init()` and sampled around one SPI
transaction, and (gd32 backend) around the per-sample loops of the ADC DSP pump
and of `CMD_ADC_STREAM_READ2`.  The results live in the RAM symbol
`bridge_timing_stats`, read over SWD.

Only transactions that pass the request CRC and reach `protocol_dispatch()` are
recorded (drains, malformed and CRC-failing frames are not).  I2C transport
timing is not instrumented (the ADC counters below record on either link).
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
preempted worst case.  READ2 runs inside the transport interrupt (SPI CS EXTI at
priority 1, I2C event at priority 2), so only a higher-priority interrupt can
land inside its bracket (the SPI CS EXTI, when READ2 came over I2C).  The bracket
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

## Bench frames for the ADC counters (I2C, BRD_I2C address 0x70)

These drive `adc_read2_sample` and `adc_pump_sample` from the host over the I2C
link (`<reg 0x00> CMD PAYLOAD CRC_lo CRC_hi`, reply `STATUS PAYLOAD CRC`; built
with `i2c_write()` from `tests/gen_protocol_vectors.py`).  `<bus>` is the
host's bus number for BRD_I2C.  None of these opcodes drive a rail, a reset
line or a PWM, and none touch flash.

| Purpose | Command | Read |
|---------|---------|------|
| `ADC_STREAM_BEGIN2` (0x3B): stream 0, channel 0, pace timer, 100000 Hz, W=512 | `i2ctransfer -f -y <bus> w16@0x70 0x00 0x3b 0x00 0x00 0x00 0x00 0xa0 0x86 0x01 0x00 0x00 0x02 0x00 0x00 0xda 0x70 r20` | status `0x00`, `ring_depth` 1024 at reply bytes 16..17 |
| `ADC_STREAM_READ2` (0x3C): stream 0, 28 samples (I2C maximum) | `i2ctransfer -f -y <bus> w6@0x70 0x00 0x3c 0x00 0x1c 0xe5 0xaf r68` | status `0x00`, `got` at byte 9 |
| `ADC_DSP_CHAIN_OPEN` (0x37) | `i2ctransfer -f -y <bus> w4@0x70 0x00 0x37 0x44 0xa7 r4` | status `0x00`, chain id at byte 1 (the two frames below assume 0) |
| `ADC_DSP_STAGE_PUSH` (0x38): chain 0, stage 0, FIR, Q31, 1 tap = 0.5 | `i2ctransfer -f -y <bus> w19@0x70 0x00 0x38 0x00 0x00 0x00 0x00 0x00 0x08 0x00 0x01 0x01 0x00 0x00 0x00 0x00 0x00 0x40 0xac 0xe3 r3` | status `0x00` |
| `ADC_DSP_CHAIN_BIND` (0x39): chain 0 to stream 0 | `i2ctransfer -f -y <bus> w6@0x70 0x00 0x39 0x00 0x00 0xa8 0x97 r3` | status `0x00` |
| `ADC_STREAM_END` (0x35): stream 0 | `i2ctransfer -f -y <bus> w5@0x70 0x00 0x35 0x00 0x6f 0xe7 r3` | status `0x00` |

BEGIN2 then a loop of READ2 fills `adc_read2_sample` from the raw ring.  BEGIN2,
OPEN, PUSH, BIND, then READ2 fills `adc_pump_sample` (the base-level pump runs on
its own once a chain is bound) and `adc_read2_sample` from the processed ring;
reset the stats between the two runs.  At 100 kHz an I2C poll cannot keep up,
so READ2 reports skipped samples in `dropped`; that does not affect the
per-sample figures, which divide by the samples actually copied.
