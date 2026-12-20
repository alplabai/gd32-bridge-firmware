### Changed

- **ADC DSP pump per-sample cost (#353 follow-up).** The FIR/IIR pump reads
  and writes the FAC through inline register accesses
  (`hal/gd32/fac_inline.h`) instead of calling the vendor `fac_flag_get()`,
  `fac_fixed_data_write()` and `fac_fixed_data_read()` for every access. Same
  registers, widths and order; the vendor library is unchanged.
- Raw and processed ring indices in the stream read, READ2 and both pumps wrap
  with a mask instead of `% ring_depth`, so the per-sample loops no longer
  divide. Stream begin now refuses a ring depth that is not a power of two no
  larger than 1024 with `BRIDGE_HW_ERR_RANGE`. No protocol watermark produces
  one; a direct HAL caller with an out-of-protocol watermark that planned a
  2048-entry (past the ring array) or zero-length ring used to be accepted.
- `hal/gd32/adc_stream.c` is built with `-fno-math-errno`, so the FFT
  magnitude's square root is an inline `vsqrt.f32`, not a call to `sqrtf`.
- Application slot A image text is 80 bytes smaller (59412 to 59332).
- Not yet measured on silicon: the before/after cycle counts are still to be
  read on the bench.

### Added

- `BRIDGE_TIMING_STATS` layout 2: `adc_pump_sample` and `adc_read2_sample`,
  cycles per sample for one pump batch and one READ2 copy loop
  (`docs/timing-stats.md`). The layout-1 offsets are unchanged.
