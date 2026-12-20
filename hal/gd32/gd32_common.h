/*
 * Copyright 2026 Alp Lab AB
 * SPDX-License-Identifier: Apache-2.0
 *
 * GD32G5x3 bridge HAL backend -- shared private declarations.
 * Split move-only from hal/bridge_hw_gd32.c (fw v0.2.8); see
 * hal/gd32/init.c for the backend-wide implementation notes.
 *
 * Type-light on purpose: this header pulls in only <stdbool.h> +
 * <stdint.h> and NEVER the vendor "gd32g5x3.h".  The per-peripheral
 * .c files include the vendor header themselves; the shared tables
 * declared below are addressed by their already-resolved uint32_t
 * peripheral/pin base values, so no vendor types leak through here.
 */

#ifndef GD32_BRIDGE_HAL_GD32_COMMON_H
#define GD32_BRIDGE_HAL_GD32_COMMON_H

#include <stdbool.h>
#include <stdint.h>

/* ----------------------------------------------------------------- */
/* Shared peripheral-table element types.                             */
/* ----------------------------------------------------------------- */

/* GPIO pad map element (table lives in gpio.c). */
typedef struct {
	uint32_t periph; /* GPIOA..GPIOF base address. */
	uint32_t pin;    /* GPIO_PIN_n bit mask.       */
} gd32_gpio_pad_t;

/* ADC channel map element (table lives in adc.c). */
typedef struct {
	uint32_t periph;    /* ADC0..ADC3 base                            */
	uint8_t  channel;   /* ADC_CHANNEL_n                              */
	uint32_t gpio_port; /* GPIOA..GPIOF                               */
	uint32_t gpio_pin;  /* GPIO_PIN_n                                 */
} gd32_adc_ch_t;

/* Quadrature-encoder map element (table lives in qenc.c). */
typedef struct {
	uint32_t timer_periph;
	uint32_t gpio_x_port;
	uint32_t gpio_x_pin;
	uint32_t gpio_y_port;
	uint32_t gpio_y_pin;
	uint32_t gpio_af;
	bool     wide; /* true: 32-bit counter (TIMER1, TIMER4).
	                * false: 16-bit counter (TIMER2, TIMER3) --
	                * bridge_hw_qenc_read() must sign-extend from
	                * int16_t instead of casting the raw uint32_t. */
} gd32_qenc_t;

/* PWM channel map element (table lives in pwm.c). */
typedef struct {
	uint32_t periph;     /* TIMER0 or TIMER7 base                          */
	uint16_t channel;    /* TIMER_CH_0..TIMER_CH_3                          */
	bool     complement; /* true: drive complementary output, false: main */
	uint32_t gpio_port;  /* GPIOA..GPIOF                                    */
	uint32_t gpio_pin;   /* GPIO_PIN_n                                     */
	uint32_t gpio_af;    /* GPIO_AF_X                                      */
} gd32_pwm_ch_t;

/* DAC channel map element (table lives in dac.c). */
typedef struct {
	uint32_t periph;    /* DAC0..DAC3 base address */
	uint8_t  out;       /* DAC_OUT0 or DAC_OUT1    */
	uint32_t gpio_port; /* GPIOA..GPIOG base addr  */
	uint32_t gpio_pin;  /* GPIO_PIN_n bit mask     */
} gd32_dac_ch_t;

/* Stream-DMA bring-up state.  Two parallel streams: stream 0 binds
 * DMA0_CH0, stream 1 binds DMA1_CH0.  Each stream owns a circular
 * ring buffer that the DMA fills peripheral-to-memory at the ADC
 * clock; bridge_hw_adc_stream_read drains samples between the host's
 * polls.  Declared here (above the single-shot read path) because
 * bridge_hw_adc_read's converter-sharing guard inspects the live
 * stream slots.
 *
 * Ring size is chosen so a 100 kHz stream fills it in ~10 ms (1024
 * samples) -- comfortably above the host's typical poll cadence yet
 * small enough to keep the SRAM footprint inside the GD32G553's
 * 128 KB budget.  Total cost: 2 streams x 1024 samples x 2 bytes =
 * 4 KB. */
#define BRIDGE_ADC_STREAM_RING_SAMPLES 1024u
#define BRIDGE_ADC_STREAM_COUNT        2u

/* Samples the FIR/IIR DSP pump filters per claim/commit pair (gh#272).
 * The FAC work runs with interrupts ON; this only amortises the two short
 * interrupt-off sections (flag test-and-set) and bounds the work discarded
 * if END lands mid-batch.  It does NOT set an interrupt-off window. */
#define ADC_DSP_PUMP_LOCK_BATCH 8u

/* Honest sample-rate contract: the requested rate is realised by a
 * dedicated pacing timer (see stream_begin), not ignored.  100 kHz
 * cap = the ring's documented design point (fills in ~10 ms); 0 is
 * INVAL at the call site, anything above the cap is RANGE. */
#define BRIDGE_ADC_STREAM_RATE_MAX_HZ 100000u

/* Burst-read state (CMD_ADC_READ), owned by adc.c.  One context per converter,
 * indexed by dense slot (ADC0..ADC3 -> 0..3); each owns its own burst DMA
 * channel (BRIDGE_ADC_BURST_DMA_CHANNELS, bridge_board_config.h), so bursts on
 * different converters run concurrently and only a same-converter request is
 * BUSY.  Non-static so the host suite can drive the DMA-complete interrupts and
 * inspect the lifecycle. */
#define ADC_BURST_COUNT 4u

#define ADC_BURST_IDLE     0u
#define ADC_BURST_RUNNING  1u /* armed, conversions + DMA in flight      */
#define ADC_BURST_ABORTING 2u /* being torn down; completion IRQ ignores */

typedef struct {
	volatile uint8_t state;         /* ADC_BURST_*                                 */
	uint32_t         periph;        /* converter the burst runs on                 */
	uint8_t          samples;       /* sequence length == DMA transfer count       */
	uint16_t         full_scale;    /* code range snapshot, for the mV conversion  */
	uint32_t         start_cycles;  /* DWT->CYCCNT at the trigger (watchdog)       */
	uint32_t         start_systick; /* SysTick period count at the trigger         */
	/* Completion callback (a bridge_hw_adc_read_done_fn).  Declared without that
	 * typedef so this header stays free of bridge_hw.h. */
	void (*done)(int rv, const uint16_t *mv, uint8_t samples);
	uint16_t codes[8]; /* DMA destination: raw right-aligned codes    */
	uint16_t mv[8];    /* converted result handed to `done`           */
} adc_burst_t;

extern adc_burst_t adc_burst[ADC_BURST_COUNT]; /* adc.c */

/* Code -> millivolts, ROUNDED to nearest (ties up).  One definition for the
 * single-shot burst and both stream read paths: truncating the division read
 * up to 1 mV low on every sample, always in the same direction.  `code` above
 * `full_scale` is clamped first; the result never exceeds adc_vref_mv. */
uint16_t adc_code_to_mv(uint32_t code, uint16_t full_scale); /* adc.c, pure */

/* Format record -- see adc.c.  Drop the "this converter already holds the
 * burst format" claim; the next burst then does the full ADCON-clear
 * reconfigure + recalibration.  Every path that reprograms a converter behind
 * the burst's back must call it. */
void adc_format_invalidate(uint32_t periph); /* adc.c */
void adc_format_invalidate_all(void);        /* adc.c */

/* Deep-sleep entry (power.c): cancel any burst and distrust every converter's
 * recorded format, since the part resumes with a gated, possibly reset ADC. */
void adc_deepsleep_quiesce(void); /* adc.c */

/* SysTick_Handler (init.c): count one 50 ms period for the burst watchdog. */
void adc_burst_systick(void); /* adc.c */

/* Any ADC_READ burst armed or being torn down (conversions + DMA in flight). */
bool adc_burst_any_running(void); /* adc.c */

/* Base-level tick (bridge_hw_tick): abort a burst that has been RUNNING longer
 * than its time bound.  Ages by elapsed DWT cycles, never by call count: the
 * main loop wakes after every interrupt, not once per SysTick period. */
void adc_burst_tick(void); /* adc.c */

/* Pacing-timer clock, NOMINAL.  TIMER5/6 are APB1 basic timers; with APB1 at
 * DIV1 they tick at the core clock (same base the PWM timers use -- see
 * PWM_TIMER_CLK_HZ).  This is the IRC8M-path value only: the prescalers are
 * derived from the live core clock (bridge_timer_prescaler() below), because
 * an HXTAL PLL tuple can land elsewhere (215.04 MHz for 24.576 MHz, see
 * clock_source.h).  The silicon validation cross-checks the result: a wrong
 * base shows up directly as a got-count mismatch over a timed dwell. */
#define BRIDGE_ADC_PACE_CLK_HZ 216000000u

/* gh#149 per-consumer DMA position tracker (see adc_stream_state_t's
 * rd_pos/pump_pos fields and adc_stream_total_written() in
 * adc_stream.c). */
typedef struct {
	uint32_t laps;
	uint16_t w;
	bool     valid;
} adc_dma_pos_t;

typedef struct {
	bool    in_use;
	uint8_t channel; /* ADC channel index this stream watches */
	/* v0.15: this stream's raw-ring length (a power of two <= RING_SAMPLES,
	 * checked at begin by adc_stream2_ring_depth_valid(): every ring index
	 * wraps with `& (ring_depth - 1)`):
	 * 1024 for a legacy BEGIN stream, adc_stream2_ring_plan() for a BEGIN2 stream with watermark
	 * W (1024 when W == 0).  The DMA count, the write-index maths, every
	 * lap-based total and the DSP pump's raw-ring indexing use THIS, not the
	 * array size.  BEGIN2 streams answer only READ2 (v2 == true); legacy
	 * streams answer only STREAM_READ. */
	uint16_t ring_depth;
	uint16_t watermark; /* BEGIN2 watermark W; 0 = no events */
	bool     v2;        /* started with BEGIN2 */
	/* READ2 accounting (hal/gd32/adc_stream2.h): delivered index D (the
	 * stream-sequence index of the next sample to deliver, mod 2^32). */
	uint32_t read2_d;
	bool     read2_undercount; /* the previous READ2 planned a transient-undercount empty read */
	uint16_t full_scale;       /* (1<<res_bits)-1 snapshot at begin, mv math */
	uint32_t dma_periph;       /* DMA0 or DMA1                          */
	uint8_t  dma_channel;      /* dma_channel_enum value                */
	uint32_t pace_timer;       /* TIMER5 (stream 0) or TIMER6 (stream 1) */
	uint16_t ring[BRIDGE_ADC_STREAM_RING_SAMPLES];
	uint16_t read_idx; /* host's consumer cursor                */
	/* Overrun accounting (adc_stream.c).  lap_count is bumped by the
	 * stream's DMA full-transfer-finish ISR on every circular-mode
	 * reload (one full "lap" of the ring); total_read accumulates the
	 * samples the host has drained.  lap_count * RING_SAMPLES + the
	 * live write index is the TOTAL the DMA ever deposited, so a
	 * backlog beyond one ring means the writer lapped the reader.
	 * volatile: written in ISR context, read from the CS-EXTI-driven
	 * stream_read path. */
	volatile uint32_t lap_count;
	/* Set by the DMA ERRIF ISR.  A transfer error stops the channel, so
	 * stream_read must fail loudly instead of reporting a permanently empty
	 * but apparently healthy ring. */
	volatile uint32_t dma_error_count;
	uint32_t          total_read;
	/* gh#149 DMA-lap coalescing recovery: per-consumer last-observed
	 * DMA position (raw lap_count + write index), used by
	 * adc_stream_total_written() to detect a ring reload whose FTF
	 * the lap ISR had not counted yet at sample time (write index
	 * regressed while lap_count stood still) and add the missed lap
	 * to that consumer's total.  Two consumers, two trackers, no
	 * shared mutation: the read path (stream_read, CS-EXTI prio 1)
	 * owns rd_pos; the base-level pump owns pump_pos.  Either may
	 * observe the same missed lap and correct its OWN total; neither
	 * writes lap_count, so the count the ISR eventually makes can
	 * never double-credit. */
	adc_dma_pos_t rd_pos;
	adc_dma_pos_t pump_pos;
	uint8_t       dsp_chain_id;
	bool          dsp_bound;

	/* --- #496 DSP runtime dispatch: filtered data plane --- */
	/* When a FIR/IIR chain is bound, the base-level pump
	 * (bridge_hw_tick) drains raw ring samples through the FAC HW into
	 * this processed ring; stream_read drains the PROCESSED ring instead
	 * of the raw one.  SPSC: the pump is the sole producer (proc_write,
	 * base level) and the sole consumer of the raw ring for this stream
	 * (pump_raw_read); stream_read (CS-EXTI) is the sole consumer
	 * (proc_read).  Monotonic counts (not indices) so backlog math is
	 * the same exact-difference form the raw path uses.  proc_write is
	 * volatile: written at base level, read in the CS-EXTI handler. */
	uint16_t          proc_ring[BRIDGE_ADC_STREAM_RING_SAMPLES];
	volatile uint32_t proc_write;    /* pump-produced sample count      */
	uint32_t          proc_read;     /* stream_read-consumed count      */
	volatile bool     proc_gap;      /* pump resynced a full ring; BUSY once */
	uint32_t          pump_raw_read; /* pump's raw-ring consumer count  */
	uint8_t           dsp_terminal;  /* terminal stage kind (0 FIR/1 IIR/3 FFT) */
	/* gh#35 sticky per-stream fault flags, set by the base-level pump,
	 * surfaced (and never cleared short of stream_end) by the DSP
	 * branch of bridge_hw_adc_stream_read: */
	bool dsp_cfg_bad; /* FAC config refused the bound chain (coeff out of
	                   * range) -> reads answer RANGE */
	bool dsp_sat;     /* FAC output/gain saturation observed -> reads
	                   * answer IO, never STATUS_OK on railed data */
} adc_stream_state_t;

/* ----------------------------------------------------------------- */
/* Table-size counts (literals; each defining TU carries a            */
/* _Static_assert that the sizeof-derived size matches these).        */
/* ----------------------------------------------------------------- */

#define GPIO_PAD_MAP_COUNT 27u /* _Static_assert against sizeof in gpio.c       */
/* gpio_pad_map bits whose E1M IO is not routed to the GD32 on the SoM
 * (rev 2625-R2): bit 8 = E1M IO24, driven by the DX-M1 on V2M and
 * unconnected on V2N (gh#298).  Read/write naming one of these bits
 * answer BRIDGE_HW_ERR_NOTIMPL (wire STATUS_NOSUPPORT). */
#define GPIO_PAD_UNROUTED_MASK ((uint32_t)1u << 8)
#define ADC_CHANNEL_MAP_COUNT  8u /* _Static_assert against sizeof in adc.c        */
#define QENC_CHANNEL_COUNT     4u /* _Static_assert against sizeof in qenc.c       */
#define PWM_CHANNEL_COUNT      8u /* _Static_assert against sizeof in pwm.c        */
#define DAC_CHANNEL_COUNT      2u /* _Static_assert against sizeof in dac.c        */

/* Bits 18/19 of the GPIO mask are sideband, not E1M pads: the Murata
 * LBEE5HY2FY-922 Wi-Fi/BT module's power enables (module has internal
 * 50 k pull-downs on both).  Named here, not just indexed, because
 * hal/gd32/init.c drives them differently from the rest of
 * `gpio_pad_map` (OUTPUT LOW at boot, not the analog park -- see the
 * boot loop in init.c and the pad-map comment in gpio.c).  REG_ON
 * power policy is the HOST's, not this firmware's: the GD32 only
 * proxies the line; it never drives it high on its own. */
#define GPIO_PAD_BT_REG_ON 18u
#define GPIO_PAD_WL_REG_ON 19u
_Static_assert(GPIO_PAD_WL_REG_ON == GPIO_PAD_BT_REG_ON + 1 &&
                   GPIO_PAD_WL_REG_ON < GPIO_PAD_MAP_COUNT,
               "GPIO_PAD_BT_REG_ON/GPIO_PAD_WL_REG_ON must stay adjacent and in-range -- "
               "init.c's boot loop walks BT_REG_ON..WL_REG_ON inclusive");

/* Bit 20 of the GPIO mask is sideband, not an E1M pad: the shared STB
 * (standby) line for the two on-module TCAN1044 CAN-FD transceivers
 * (U15/U16).  Named here, not just indexed, because hal/gd32/init.c
 * drives it differently from the rest of `gpio_pad_map` (OUTPUT HIGH
 * at boot = standby, not the analog park -- see the boot loop in init.c
 * and the pad-map comment in gpio.c).  CAN-bus power-up policy is the
 * HOST's, not this firmware's: the GD32 only proxies the line; it
 * never takes the bus out of standby on its own. */
#define GPIO_PAD_CAN_STBY 20u
/* Bits 21/22 are ordinary E1M pads (IO15 = PB4, IO26 = PC2). */
#define GPIO_PAD_E1M_IO15 21u
#define GPIO_PAD_E1M_IO26 22u
/* Bits 23..26 are sideband, not E1M pads: the camera LDO enables
 * CAM_EN_LDO0..3 (PC3, PE8, PE7, PE10).
 * Output-only: hal/gd32/init.c boots them OUTPUT LOW (LDOs off).  Power
 * policy is the HOST's; the GD32 only proxies a CMD_GPIO_WRITE. */
#define GPIO_PAD_CAM_EN_LDO0 23u
#define GPIO_PAD_CAM_EN_LDO3 26u
_Static_assert(GPIO_PAD_CAM_EN_LDO3 == GPIO_PAD_CAM_EN_LDO0 + 3u &&
                   GPIO_PAD_CAM_EN_LDO3 + 1u == GPIO_PAD_MAP_COUNT,
               "gpio_pad_map ends at CAM_EN_LDO3; init.c walks LDO0..LDO3 inclusive");
_Static_assert(GPIO_PAD_CAN_STBY < GPIO_PAD_MAP_COUNT,
               "GPIO_PAD_CAN_STBY must be in-range -- init.c's boot loop treats it "
               "as a single-bit sideband pad, same posture as BT/WL_REG_ON");

/* ----------------------------------------------------------------- */
/* Shared analog + timer constants.                                   */
/* ----------------------------------------------------------------- */

/* Boot default / fallback VREF for the ADC's right-aligned code ->
 * millivolt conversion.  V2N's analog supply is 1.8 V
 * (maintainer-confirmed against the schematic).  The value actually used
 * by every conversion is the runtime adc_vref_mv (block below), which
 * starts at this default; dac.c aliases DAC_VREF_MV to adc_vref_mv so the
 * ADC and DAC sides cannot drift apart (they did once;
 * alp-sdk-internal gd32-bridge-firmware#59).  ADC_FULL_SCALE is the 12-bit default;
 * when a channel is reconfigured to a lower resolution via
 * bridge_hw_adc_configure the code range shrinks (10b -> 1023, 8b ->
 * 255, 6b -> 63), so the read paths divide by adc_full_scale_for_bits()
 * of the channel's cached resolution rather than this constant.
 * Oversampling keeps the code range at the selected resolution's
 * full-scale (see adc_oversample_params: shift == log2(ratio)
 * normalises the accumulator), so full-scale tracks resolution alone. */
#define ADC_VREF_MV    1800u
#define ADC_FULL_SCALE 4095u

/* Runtime ADC/DAC reference (gd32-bridge-firmware#59).  ADC_VREF_MV above
 * is only the BOOT DEFAULT / fallback: adc_vref_measure() (adc.c) reads
 * the internal VREFINT channel once at boot and derives the real
 * reference from it, clamped to [ADC_VREF_MIN_MV, ADC_VREF_MAX_MV].
 * Every code<->mV conversion (adc.c, adc_stream.c, dac.c) uses
 * adc_vref_mv, never the macro.  Read-only diagnostic: SWD-read the
 * `adc_vref_mv` symbol (uint16_t, mV) and `adc_vrefint_code` (uint16_t
 * raw average VREFINT code, 0 = measurement failed).  The GD32G553 exposes NO factory
 * VREFINT calibration word (only the temperature-sensor ones), so the
 * derivation uses the datasheet-typical VREFINT figure below. */
/* Datasheet-typical VREFINT, not yet checked against the datasheet table
 * or silicon; its tolerance is the accuracy ceiling of the derived
 * reference.  Cite the table here once verified (bench step in
 * docs/BENCH.md 0.1). */
#define ADC_VREFINT_TYP_MV 1200u
#define ADC_VREF_MIN_MV    1700u
#define ADC_VREF_MAX_MV    1900u

/* Resolution + oversample bounds honoured by bridge_hw_adc_configure. */
#define ADC_RES_BITS_DEFAULT     12u
#define ADC_OVERSAMPLE_RATIO_MAX 256u /* power-of-two ratios 1..256 */

/* Default sample time used for single-shot reads.  240 cycles gives
 * an external source plenty of settling time for a high-impedance
 * input divider, at the cost of slower conversion: at
 * ADC_CLK_SYNC_HCLK_DIV6 with HCLK=216 MHz, 240 ADCCK sample cycles
 * plus 12.5 ADCCK conversion cycles take about 7.0 us. */
#define ADC_DEFAULT_SAMPLE_CYCLES 240u

/* Handler-residency budget for one CMD_ADC_READ (#135).
 *
 * (History -- this is the residency that motivated the budget.  The SPI link
 * no longer polls conversions in the ISR; see the end of this comment.)
 *
 * bridge_hw_adc_read used to serialise `samples x oversample_ratio` hardware
 * conversions inside a transport ISR, and BOTH multipliers are settable
 * over the wire.  On the HEALTHY path -- no timeout, STATUS_OK -- the
 * wire-legal pair
 *     CMD_ADC_CONFIGURE(channel=0, oversample_ratio=256, sample_cycles=638)
 *     CMD_ADC_READ(channel=0, samples=8)
 * occupied the SPI CS-EXTI handler at NVIC group priority 1 for ~37 ms.
 * For that whole window I2C0_EV/I2C0_ER (group priority 2) cannot run;
 * if the I2C side was addressed the bridge holds SCL low the entire time
 * (clock stretching is enabled in bridge_transport_i2c_hw_init and no
 * I2C timeout is configured anywhere), stalling the SHARED BRD_I2C bus
 * and not just this bridge; and base level -- bridge_hw_dsp_pump() and
 * ota_erase_tick() -- does not run at all.
 *
 * #17 bounds the FAULT path, where the converter is wedged.  This is the
 * NOMINAL path: the operation completes correctly and #17's bound never
 * fires, because it is roughly two orders of magnitude too loose to.
 *
 * The residency model, all of it sourced in this tree:
 *   ADCCK   = HCLK / 6 = 216 MHz / 6 = 36 MHz (ADC_CLK_SYNC_HCLK_DIV6,
 *             adc_shared_clock_init)
 *   one conversion = sample_cycles + 12.5 ADCCK  (the 12-bit figure this
 *             header already quotes above: 240 + 12.5 at 36 MHz ~= 7.0 us)
 *   one triggered sample with oversampling = ratio x that
 *   total  = samples x floored_ratio x (sample_cycles + 12.5) / ADCCK
 * Checked against the report: 8 x 256 x (638 + 12.5) / 36 MHz = 37.0 ms.
 *
 * Arithmetic is done in HALF ADCCK cycles so the 12.5 stays exact in
 * integers: ADC_READ_CONV_HALF_CYCLES_12B is 25, and the budget converts
 * to 2 x ADCCK x us / 1e6 half-cycles.
 *
 * 12.5 is used for EVERY resolution.  Lower widths convert in fewer
 * cycles, so this over-estimates them -- deliberately: over-estimating
 * can only reject a marginal read that would have fit, while
 * under-estimating admits one that overruns, and 12.5 is the only
 * conversion figure this tree actually sources.
 *
 * What 1 ms permits, given GD32_BRIDGE_ADC_MAX_SAMPLES == 8:
 *   sample_cycles = 240 (default) -> oversample ratio up to 16
 *   sample_cycles = 638 (max)     -> oversample ratio up to 4
 *   sample_cycles = 2   (min)     -> the full 256, with room to spare
 * So the budget constrains the PRODUCT, not either factor: 256x
 * oversampling stays reachable, just not stacked on a 638-cycle window.
 *
 * The SPI link no longer holds the handler for this long: its read is armed
 * in the ISR and finished by the burst DMA-complete interrupt (adc.c), so
 * this ceiling now bounds how long a burst may occupy the converter and its
 * burst DMA channel (and how long the blocking I2C read may wait),
 * not an ISR residency.  It is kept as-is: tightening or dropping it would
 * change which CMD_ADC_READ requests answer STATUS_OUT_OF_RANGE. */
#define ADC_READ_ISR_BUDGET_US        1000u
#define ADC_READ_CONV_HALF_CYCLES_12B 25u /* 12.5 ADCCK, doubled */
/* Nominal core clock the ADCCK figure and the burst time bounds assume. */
#define ADC_READ_NOMINAL_CORE_HZ 216000000u
#define ADC_READ_ADCCK_HZ        (ADC_READ_NOMINAL_CORE_HZ / 6u) /* ADC_CLK_SYNC_HCLK_DIV6 */
#define ADC_READ_BUDGET_HALF_CYCLES \
	((uint32_t)((2ull * ADC_READ_ADCCK_HZ * ADC_READ_ISR_BUDGET_US) / 1000000ull))

/* #127 -- the one-suffix trap.  The vendor's clock selector in
 * system_gd32g5x3.c is
 *     #if !(defined(GD32G553XXX3) || defined(GD32G533XXX3))
 * and defining EITHER of those legitimate part-variant macros silently
 * flips SYSCLK to 170000000 while every 216000000u literal below stays
 * put: 27 % wrong PWM periods, ADC pacing and DWT timing, with no
 * diagnostic anywhere.  The asymmetry makes it worse than it sounds --
 * hal/transport_hw_gd32.c derives I2C timing at RUNTIME from
 * rcu_clock_freq_get(CK_APB1), so I2C keeps working while everything
 * else drifts, which is the shape that reads as "a timer bug" rather
 * than "a clock bug".  Refuse to build instead.  Lifting this needs the
 * literals below to move with it, not just the #error to be deleted. */
#if defined(GD32G553XXX3) || defined(GD32G533XXX3)
#error \
    "GD32G553XXX3/GD32G533XXX3 select the vendor's 170 MHz clock tree, but PWM_TIMER_CLK_HZ and BRIDGE_ADC_PACE_CLK_HZ below are hardcoded 216000000u. Re-derive both (and PWM_TIMER_PRESCALER) before defining either macro -- see #127."
#endif

/* TIMER core clock.  This SoM's SystemInit override runs SYSCLK at
 * 216 MHz (216M-PLL-IRC8M -- see vendor/gd32_firmware_library/
 * patches/system_gd32g5x3-irc8m.patch) with APB1/APB2 at DIV1, so CK_TIMER =
 * 216 MHz at every timer counter input.  GigaDevice's own PWM
 * example states the same base ("TIMER0 frequency is fixed to
 * 216MHz").  NOTE 2026-06-04: this was wrongly coded as 240 MHz
 * through v0.2.3 -- every PWM period was ~11 % long (a commanded
 * 1 kHz physically ran ~900 Hz).  1 ns LSB resolution would need a
 * faster counter; we instead round period_ns + duty_ns down to a
 * 1 us cycle by fixing the prescaler at (216 - 1) so the
 * counter ticks at exactly 1 MHz.  ARR fits edge-aligned periods up
 * to 65.536 ms and center-aligned periods up to 131.070 ms. */
#define PWM_TIMER_CLK_HZ    216000000u
#define PWM_TIMER_PRESCALER (216u - 1u) /* NOMINAL 216 MHz -> 1 MHz tick; see below */
#define PWM_TIMER_TICK_NS   1000u       /* 1 us per timer tick      */
#define PWM_TIMER_ARR_MAX   0xFFFFu     /* 16-bit auto-reload limit */

/* #127 -- pin the two invariants that are checkable at COMPILE time.
 *
 * The first: BRIDGE_ADC_PACE_CLK_HZ above and PWM_TIMER_CLK_HZ here are
 * two independent spellings of the same fact (both timer groups run off
 * the core clock with APB1/APB2 at DIV1).  Two copies of a number drift;
 * one of them drifting is invisible until a bench measurement catches it.
 *
 * The second: PWM_TIMER_TICK_NS claims a 1 us tick and PWM_TIMER_PRESCALER
 * is what actually produces it.  This is exactly the shape of the defect
 * that shipped through v0.2.3 -- the clock was coded as 240 MHz while the
 * prescaler stayed (216 - 1), so every commanded 1 kHz physically ran
 * ~900 Hz.  A compile-time check makes that class of edit un-shippable.
 *
 * Neither of these can check the clock is REALLY 216 MHz -- that is a
 * runtime fact established by a SystemInit() this repo does not own.  See
 * bridge_core_clock_hz below and #127 for that half. */
_Static_assert(PWM_TIMER_CLK_HZ == BRIDGE_ADC_PACE_CLK_HZ,
               "the PWM and ADC-pacing timer bases must be the same core clock (#127)");
_Static_assert(PWM_TIMER_CLK_HZ / (PWM_TIMER_PRESCALER + 1u) == 1000000000u / PWM_TIMER_TICK_NS,
               "PWM_TIMER_PRESCALER does not produce the tick PWM_TIMER_TICK_NS claims (#127)");

/* The core clock as the vendor's SystemInit() ACTUALLY left it, sampled
 * by SystemCoreClockUpdate() at the head of bridge_hw_init() (#127).
 * Before that call this repo never referenced SystemCoreClock at all --
 * every timing constant above was asserted against a number no code
 * checked.
 *
 * `bridge_core_clock_matches` is false when the running clock disagrees
 * with the SYSCLK the active clock selection is meant to produce
 * (bridge_clock_core_matches(): 216 MHz on the IRC8M PLL, the table entry
 * on HXTAL, hal/gd32/clock_source.h) -- e.g. after a failed relock leaves the
 * part on the bare 8 MHz IRC8M.  The PWM and ADC-pacing prescalers are
 * derived from bridge_core_clock_hz at run time (bridge_timer_prescaler()
 * below), so a legitimate non-216 MHz SYSCLK keeps their ticks right; the
 * 216 MHz literals above are the nominal IRC8M-path values.  Both variables
 * are non-static so a bench SWD read can see them without a wire change. */
extern uint32_t bridge_core_clock_hz;      /* init.c */
extern bool     bridge_core_clock_matches; /* init.c */

/* Timer prescaler field for a `tick_hz` tick from the LIVE core clock
 * (APB prescalers are DIV1, so the timers run at SYSCLK).  Rounded to the
 * nearest divider: 215.04 MHz -> /215 -> 1.0002 MHz where the fixed
 * (216 - 1) would be 0.44% slow.  A timer programmed BEFORE a core-clock
 * change keeps its old prescaler, which is why the host-requested HXTAL
 * switch (bridge_clock_try_hxtal) is REFUSED while any PWM channel or ADC
 * stream is active, and re-programs the idle PWM timers (pwm_timers_resync)
 * once it succeeds; the ADC pacing is re-derived per stream. */
static inline uint32_t bridge_timer_prescaler(uint32_t tick_hz)
{
	const uint32_t div = (bridge_core_clock_hz + tick_hz / 2u) / tick_hz;
	return (div != 0u ? div : 1u) - 1u;
}

/* power.c: re-select the PLL after a Deep-sleep exit (gh#12); false on timeout. */
bool bridge_clock_restore_after_deepsleep(void);

/* ----------------------------------------------------------------- */
/* Shared tables (defined in the TU named per line).                  */
/* ----------------------------------------------------------------- */

/* I2C3 master proxy (v0.17, i2cm.c): init at bridge_hw_init(), job pump at
 * base level from bridge_hw_tick() (never a transport ISR), wake hook from
 * the Deep-sleep exit in power.c. */
void bridge_hw_i2cm_init(void);
void bridge_hw_i2cm_tick(void);
void bridge_hw_i2cm_wake(void);

extern const gd32_gpio_pad_t gpio_pad_map[GPIO_PAD_MAP_COUNT];   /* gpio.c */
extern bool                  gpio_is_output[GPIO_PAD_MAP_COUNT]; /* gpio.c */
/* gh#66 lazy INPUT promotion state (read side; gpio.c).  Non-static so
 * the gpio_grouped host suite can reset it between cases, same pattern
 * as gpio_is_output. */
extern bool                gpio_input_promoted[GPIO_PAD_MAP_COUNT];
extern const gd32_adc_ch_t adc_channels_map[ADC_CHANNEL_MAP_COUNT]; /* adc.c */
extern uint16_t            adc_sample_cycles_cache[8];              /* adc.c */

/* Per-converter ownership interlock (#133) -- adc.c owns the flags; the
 * streaming path in adc_stream.c claims the same converter around its own
 * reconfigure.  claim() is a test-and-set with interrupts masked and
 * returns false when another context already holds `periph`; the loser
 * must answer BRIDGE_HW_ERR_BUSY rather than proceed.  Every path that
 * claimed must release, including error returns.  `periph` is an ADC base
 * address (ADC0..ADC3), passed as uint32_t so this header stays free of
 * the vendor device header. */
bool                       adc_periph_claim(uint32_t periph);    /* adc.c */
void                       adc_periph_release(uint32_t periph);  /* adc.c */
extern uint8_t             adc_resolution_bits_cache[8];         /* adc.c */
extern uint16_t            adc_oversample_ratio_cache[8];        /* adc.c */
extern const gd32_qenc_t   qenc_map[QENC_CHANNEL_COUNT];         /* qenc.c */
extern const gd32_pwm_ch_t pwm_channels[PWM_CHANNEL_COUNT];      /* pwm.c */
extern const gd32_dac_ch_t dac_channels[DAC_CHANNEL_COUNT];      /* dac.c */
extern adc_stream_state_t  adc_streams[BRIDGE_ADC_STREAM_COUNT]; /* adc_stream.c */
extern bool                trng_started;                         /* trng.c */
extern bool                trng_ready;                           /* trng.c */
extern bool                vref_ok;                              /* vref.c */

/* ----------------------------------------------------------------- */
/* Shared helpers (defined in the TU named per line).                 */
/* ----------------------------------------------------------------- */

bool trng_start(void);       /* trng.c */
bool trng_poll_ready(void);  /* trng.c */
bool vref_ready_check(void); /* vref.c, ISR-safe: only notes a late lock */
/* vref.c: a late VREFRDY was noted and the base-level re-measure has not run
 * yet, so adc_vref_mv may still change (BEGIN2 answers NOT_READY meanwhile). */
bool vref_remeasure_pending_get(void);
void vref_late_tick(void); /* vref.c, base level: measure + publish vref_ok */
/* Boot-only sequence: reset all converters, set the two shared clock domains
 * once (ADC0 covers ADC0/1/2; ADC3 covers itself), then initialise each
 * converter.  Request paths must use adc_periph_restore() instead so a
 * sibling stream never sees a shared-clock rewrite. */
void            adc_periph_boot_reset_all(void);              /* adc.c */
void            adc_shared_clock_init(void);                  /* adc.c */
bool            adc_periph_boot_init(uint32_t periph);        /* adc.c */
extern uint16_t adc_vrefint_code;                             /* adc.c */
extern uint16_t adc_vref_mv;                                  /* adc.c */
uint16_t        adc_vref_mv_from_code(uint32_t vrefint_code); /* adc.c, pure */
bool            adc_vref_measure(void);              /* adc.c, boot / base level, ADC0 claimed */
bool            adc_periph_restore(uint32_t periph); /* adc.c */
/* DMAMUX request id for a converter (DMA_REQUEST_ADCn); adc.c.  Returned as
 * uint32_t so this header stays free of the vendor device header. */
uint32_t adc_dma_request_id(uint32_t periph); /* adc.c */

/* Bounded RSTCLB/CLB calibration cycle (UM Rev1.2 17.4.1, p.424-425),
 * shared with the stream path: any ADCON toggle invalidates the
 * calibration factor (it is applied only "until the next ADC
 * power-off"), so every re-enable on the request path -- single-shot
 * read, stream_begin, and the stream ROVF recovery -- must recalibrate
 * rather than assume boot calibration survived. */
bool adc_calibrate_bounded(uint32_t periph); /* adc.c */

/* Resolution/oversample helpers (adc.c) shared with the stream path.
 * adc_full_scale_for_bits maps a cached resolution to its code range;
 * adc_apply_conv_format programs a channel's cached resolution +
 * oversample into the ADC (caller MUST hold the converter disabled --
 * DRES/OVSAMPCTL only latch with ADCON == 0). */
uint16_t adc_full_scale_for_bits(uint8_t bits); /* adc.c */
/* The oversample ratio the converter really runs for `channel`: the cached
 * ratio floored to a power of two in [1, 256].  The ADC_READ residency budget
 * and the BEGIN2 conversion-time check both use it. */
uint16_t adc_effective_ratio(uint8_t channel);                    /* adc.c */
void     adc_apply_conv_format(uint32_t periph, uint8_t channel); /* adc.c */
void     qenc_channel_init(const gd32_qenc_t *e);                 /* qenc.c */
void     pwm_timer_init(uint32_t periph);                         /* pwm.c */
void     pwm_timers_resync(void); /* pwm.c: re-derive prescalers after a clock switch */
void     pwm_channel_init(const gd32_pwm_ch_t *ch); /* pwm.c */
bool     pwm_any_claimed(void);                /* pwm.c: a continuous output or capture is live */
bool     adc_stream_any_active(void);          /* adc_stream.c */
bool     bridge_link_quiet(void);              /* power.c: CS high, no I2C txn / pending edge */
void     pwm_channel_claim(uint8_t channel);   /* pwm.c */
void     pwm_channel_release(uint8_t channel); /* pwm.c */
void     se_reset_init(void);                  /* se_reset.c */

/* Low-power gate queries (power.c): true while the feature is live. */
bool bridge_adc_streams_active(void); /* adc_stream.c */
bool bridge_pwm_claims_active(void);  /* pwm.c */
bool bridge_dac_driven(void);         /* dac.c */
bool bridge_hw_i2cm_busy(void);       /* i2cm proxy job live; weak idle default in power.c */

/* Per-timer CAR shadow-promotion tracking (pwm_capture.c owns the
 * state; see the comment above pwm_capture_active_car).  pwm.c calls
 * these instead of re-deriving promotion from a raw TIMER_CAR read,
 * which is ambiguous once a second write lands before the first one
 * is confirmed promoted (#82 review, the pwm_capture.c major).
 *   - defer:  a write left in the ARSE preload only (no forced UPG,
 *             the common already-running PWM_SET case) -- becomes
 *             active at the timer's own next update event.
 *   - commit: a write whose promotion THIS call forces synchronously
 *             (bridge_hw_pwm_set's halted-recovery path, or
 *             bridge_hw_pwm_single_pulse's forced UPG) -- becomes
 *             active immediately, no defer needed. */
void pwm_car_shadow_defer(uint32_t periph, uint32_t car);  /* pwm_capture.c */
void pwm_car_shadow_commit(uint32_t periph, uint32_t car); /* pwm_capture.c */

#endif /* GD32_BRIDGE_HAL_GD32_COMMON_H */
