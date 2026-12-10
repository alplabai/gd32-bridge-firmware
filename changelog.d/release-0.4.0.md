### Changed

- Firmware 0.4.0: wire protocol 0.17.0, carrying the 0.15 (BIG_FRAME, ATTN,
  ADC STREAM2, BATCH, I2C allow-list), 0.16 (GPIO pads 21/22, IO15/IO26) and
  0.17 (I2C3 master proxy, `CAM_EN_LDO0..3`, PWM over I2C) work and ADC_READ
  via DMA (#345, #346, #347, #348). alp-sdk `dev` already gates the new
  features at protocol minors 15, 16 and 17.

### Bench status (E1M-V2M103 2026W38-000A, E1M-X EVK, 2026-12-10)

- Verified on silicon from the V2N Linux side: GET_VERSION 0.17.0, 3/3 cold
  boots, the som-0.2.3 functional test (secure element reset and read included),
  IO15 driving an SN65DSI83 enable, IO26 drive and read-back, `CAM_EN_LDO0..3`
  set/clear, PWM0 as a 500 Hz backlight PWM and PWM1 start/stop at the shared
  period.
- I2C3 proxy: registers and reports `GD32_I2CM_BUS_STUCK` on the E1M-X EVK,
  whose I2C3 net (pads A23/A24) has no powered pull-ups; no device transfer was
  possible there.
- Not verified on hardware (SPI link only reachable from the CM33): ADC_READ via
  DMA and pacing, ATTN on PA14, 256-byte BIG_FRAME, BATCH, ADC STREAM2
  (BEGIN2/READ2), Deep-sleep wake and its reply-drain and I2C3 gates, and the
  PB4 reset state. Released on the maintainer's decision with these listed.
