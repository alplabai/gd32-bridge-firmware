/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Host-only test double for the GD32G5x3 vendor SPL header.
 *
 * This is NOT a general-purpose GD32 mock -- it exists to let
 * hal/gd32/adc.c and hal/gd32/adc_stream.c compile and run, UNMODIFIED,
 * on the host, so a small set of register-level SEQUENCE assertions
 * (adc_enable -> calibrate, ROVF-clear-before-enable, DMA FTF clear on
 * ROVF recovery) can be pinned without hardware (#77: no CI job compiles
 * hal/gd32/ sources today).  Function names/signatures mirror the real
 * vendor headers (vendor/gd32_firmware_library/upstream/.../
 * gd32g5x3_adc.h, gd32g5x3_dma.h, gd32g5x3_timer.h, gd32g5x3_trigsel.h,
 * gd32g5x3_fac.h, gd32g5x3_fft.h, gd32g5x3_misc.h) exactly, checked by
 * hand against those files -- ONLY the call sites the two source files
 * under test actually use are given a real behaviour; everything else
 * (FAC/FFT programming, timers, TRIGSEL, NVIC, RCU) is a harmless no-op
 * stub, present purely so the translation unit links.
 */
#ifndef GD32_BRIDGE_MOCK_GD32G5X3_H
#define GD32_BRIDGE_MOCK_GD32G5X3_H

#include <stdbool.h>
#include <stdint.h>

/* ------------------------------------------------------------------ */
/* Event log -- the register-sequence gate's data source.              */
/* ------------------------------------------------------------------ */

#define MOCK_SEQ_MAX 512

typedef struct {
	const char *name;   /* event tag, e.g. "adc_enable"            */
	uint32_t    periph; /* the peripheral/channel argument, if any */
	uint32_t    arg;    /* a secondary argument (e.g. a flag mask) */
} mock_seq_evt_t;

extern mock_seq_evt_t    mock_seq[MOCK_SEQ_MAX];
extern int               mock_seq_n;
extern volatile uint32_t mock_primask;
extern uint32_t          mock_rcu_lock_violations;

void mock_seq_reset(void);
void mock_seq_log(const char *name, uint32_t periph, uint32_t arg);
typedef void (*mock_hook_t)(void);
/* Fire a one-shot callback on the Nth subsequent bridge_irq_lock() entry,
 * before the mock marks interrupts disabled. */
void     mock_irq_set_lock_hook(uint32_t locks_until_hook, mock_hook_t hook);
uint32_t mock_irq_get_primask(void);
/* bridge_irq_lock() entries since the last mock_seq_reset(). */
extern uint32_t mock_irq_lock_count;
/* First/last index of an event matching name (+ periph if periph !=
 * MOCK_ANY_PERIPH), searched over [from, mock_seq_n).  Returns -1 if
 * not found. */
#define MOCK_ANY_PERIPH 0xFFFFFFFFu
int mock_seq_find_from(const char *name, uint32_t periph, int from);

/* ------------------------------------------------------------------ */
/* Flag status + peripheral base "addresses" (plain small integers --  */
/* used only as array indices by this mock, never dereferenced as      */
/* real memory).                                                       */
/* ------------------------------------------------------------------ */

typedef enum { RESET = 0, SET = !RESET } FlagStatus;

#define ADC0           ((uint32_t)0u)
#define ADC1           ((uint32_t)1u)
#define ADC2           ((uint32_t)2u)
#define ADC3           ((uint32_t)3u)
#define MOCK_ADC_COUNT 4u

#define DMA0 ((uint32_t)0u)
#define DMA1 ((uint32_t)1u)

#define GPIOA       ((uint32_t)0u)
#define GPIOB       ((uint32_t)1u)
#define GPIOC       ((uint32_t)2u)
#define GPIOD       ((uint32_t)3u)
#define GPIOE       ((uint32_t)4u)
#define GPIOF       ((uint32_t)5u)
#define GPIO_PIN_2  ((uint32_t)(1u << 2))
#define GPIO_PIN_3  ((uint32_t)(1u << 3))
#define GPIO_PIN_4  ((uint32_t)(1u << 4))
#define GPIO_PIN_5  ((uint32_t)(1u << 5))
#define GPIO_PIN_9  ((uint32_t)(1u << 9))
#define GPIO_PIN_11 ((uint32_t)(1u << 11))
#define GPIO_PIN_12 ((uint32_t)(1u << 12))
#define GPIO_PIN_13 ((uint32_t)(1u << 13))

#define ADC_CHANNEL_2  ((uint8_t)2u)
#define ADC_CHANNEL_3  ((uint8_t)3u)
#define ADC_CHANNEL_4  ((uint8_t)4u)
#define ADC_CHANNEL_12 ((uint8_t)12u)
#define ADC_CHANNEL_13 ((uint8_t)13u)
#define ADC_CHANNEL_18 ((uint8_t)18u)

typedef enum { DISABLE = 0, ENABLE = !DISABLE } ControlStatus;
#define ADC_CHANNEL_INTERNAL_VREFINT ((uint32_t)(1u << 24))
void adc_internal_channel_config(uint32_t adc_periph, uint32_t internal_channel, ControlStatus s);

#define ADC_RESOLUTION_12B 0u
#define ADC_RESOLUTION_10B 1u
#define ADC_RESOLUTION_8B  2u
#define ADC_RESOLUTION_6B  3u

#define ADC_CLK_SYNC_HCLK_DIV6   0u
#define ADC_DATAALIGN_RIGHT      0u
#define ADC_ROUTINE_CHANNEL      0u
#define EXTERNAL_TRIGGER_DISABLE 0u
#define EXTERNAL_TRIGGER_RISING  1u

#define ADC_SCAN_MODE ((uint32_t)(1u << 8))
void adc_special_function_config(uint32_t adc_periph, uint32_t function, ControlStatus newvalue);

#define ADC_FLAG_EOC  ((uint32_t)(1u << 0))
#define ADC_FLAG_ROVF ((uint32_t)(1u << 1))

#define ADC_OVERSAMPLING_ALL_CONVERT 0u
#define OVSCR_OVSS(n)                (n)

/* Only these two bits are ever touched via ADC_CTL1() in the code
 * under test (both inside adc_calibrate_bounded) -- real values,
 * matching gd32g5x3_adc.h's ADC_CTL1_RSTCLB/ADC_CTL1_CLB bit
 * positions, so a stray extra use elsewhere would still behave
 * sanely instead of aliasing another field. */
#define ADC_CTL1_RSTCLB ((uint32_t)(1u << 3))
#define ADC_CTL1_CLB    ((uint32_t)(1u << 2))

/* ADC_CTL1(periph): the ONLY register the code under test manipulates
 * directly (both uses live inside adc_calibrate_bounded).  Modelled as
 * a real 4-entry register file, accessed through a logging function so
 * calibration activity shows up in the sequence log -- and made to
 * "complete" after a few touches, simulating a healthy RSTCLB/CLB FSM,
 * so the bounded loop returns quickly instead of spinning its full
 * ~100000-iteration ceiling (still exercised, just not for real time). */
extern uint32_t mock_adc_ctl1[MOCK_ADC_COUNT];
uint32_t       *mock_adc_ctl1_ref(uint32_t periph);
#define ADC_CTL1(periph) (*mock_adc_ctl1_ref(periph))

/* ADC_RDATA is only READ into a struct field (init.periph_addr = &ADC_
 * RDATA(...)) in the code under test, never dereferenced by this mock
 * -- a distinct placeholder number per peripheral is enough. */
#define ADC_RDATA(periph) (mock_adc_rdata_dummy[(periph)])
extern uint32_t mock_adc_rdata_dummy[MOCK_ADC_COUNT];

/* ------------------------------------------------------------------ */
/* ADC function surface.                                               */
/* ------------------------------------------------------------------ */

void adc_deinit(uint32_t adc_periph);
void adc_clock_config(uint32_t adc_periph, uint32_t prescaler);
void adc_data_alignment_config(uint32_t adc_periph, uint32_t data_alignment);
void adc_enable(uint32_t adc_periph);
void adc_disable(uint32_t adc_periph);
void adc_resolution_config(uint32_t adc_periph, uint32_t resolution);
void adc_dma_mode_enable(uint32_t adc_periph);
void adc_dma_mode_disable(uint32_t adc_periph);
void adc_dma_request_after_last_enable(uint32_t adc_periph);
void adc_dma_request_after_last_disable(uint32_t adc_periph);
void adc_channel_length_config(uint32_t adc_periph, uint8_t adc_sequence, uint32_t length);
void adc_routine_channel_config(uint32_t adc_periph,
                                uint8_t  rank,
                                uint8_t  adc_channel,
                                uint32_t sample_time);
void adc_external_trigger_config(uint32_t adc_periph, uint8_t adc_sequence, uint32_t trigger_mode);
void adc_software_trigger_enable(uint32_t adc_periph, uint8_t adc_sequence);
uint32_t adc_routine_data_read(uint32_t adc_periph);
void adc_oversample_mode_config(uint32_t adc_periph, uint32_t mode, uint32_t shift, uint16_t ratio);
void adc_oversample_mode_enable(uint32_t adc_periph);
void adc_oversample_mode_disable(uint32_t adc_periph);
FlagStatus adc_flag_get(uint32_t adc_periph, uint32_t flag);
void       adc_flag_clear(uint32_t adc_periph, uint32_t flag);

/* Test-only hooks (not part of any real vendor header) -- let a test
 * drive the mocked ADC_FLAG_ROVF bit and control adc_routine_data_read's
 * return value without reaching into the driver's private state. */
void     mock_adc_set_flag(uint32_t periph, uint32_t flag, FlagStatus state);
void     mock_adc_set_routine_data(uint32_t code);
uint32_t mock_adc_get_routine_data(void);
extern bool
    mock_adc_internal_ch_on; /* last internal-channel state; the seq log overflows on a timeout */
extern bool mock_adc_eoc_stuck; /* true: triggers never raise EOC */
extern bool mock_vref_ready;    /* VREFRDY level seen by vref_status_get() */
FlagStatus  vref_status_get(void);

/* ------------------------------------------------------------------ */
/* DMA function surface.                                               */
/* ------------------------------------------------------------------ */

typedef enum { DMA_CH0 = 0, DMA_CH1 = 1, DMA_CH2 = 2, DMA_CH3 = 3, DMA_CH4 = 4 } dma_channel_enum;
#define MOCK_DMA_CH_COUNT 5u

#define DMA_PERIPHERAL_TO_MEMORY    0u
#define DMA_PERIPH_INCREASE_DISABLE 0u
#define DMA_MEMORY_INCREASE_ENABLE  1u
#define DMA_PERIPHERAL_WIDTH_16BIT  0u
#define DMA_MEMORY_WIDTH_16BIT      0u
#define DMA_PRIORITY_MEDIUM         0u
#define DMA_PRIORITY_HIGH           1u
#define DMA_REQUEST_ADC0            0u
#define DMA_REQUEST_ADC1            1u
#define DMA_REQUEST_ADC2            2u
#define DMA_REQUEST_ADC3            3u
#define DMA_FLAG_FTF                ((uint32_t)(1u << 0))
#define DMA_FLAG_ERR                ((uint32_t)(1u << 1))
#define DMA_FLAG_HTF                ((uint32_t)(1u << 2))
#define DMA_INT_FTF                 ((uint32_t)(1u << 0))
#define DMA_INT_ERR                 ((uint32_t)(1u << 1))
#define DMA_INT_HTF                 ((uint32_t)(1u << 2))
#define DMA_INT_FLAG_FTF            ((uint32_t)(1u << 0))
#define DMA_INT_FLAG_ERR            ((uint32_t)(1u << 1))
#define DMA_INT_FLAG_HTF            ((uint32_t)(1u << 2))
#define DMA_CHXCTL_CHEN             ((uint32_t)(1u << 0))

extern uint32_t *mock_dma_chctl_ref(uint32_t dma_periph, dma_channel_enum channelx);
#define DMA_CHCTL(dma_periph, channelx) (*mock_dma_chctl_ref((dma_periph), (channelx)))

extern uint32_t *mock_dmamux_chcfg_ref(uint32_t channel);
#define DMAMUX_RM_CHXCFG(channel) (*mock_dmamux_chcfg_ref(channel))
#define DMAMUX_RM_CHXCFG_MUXID    ((uint32_t)0x7fu)

typedef struct {
	uint32_t periph_addr;
	uint32_t periph_width;
	uint32_t memory_addr;
	uint32_t memory_width;
	uint32_t number;
	uint32_t priority;
	uint8_t  periph_inc;
	uint8_t  memory_inc;
	uint8_t  direction;
	uint32_t request;
} dma_parameter_struct;

void dma_deinit(uint32_t dma_periph, dma_channel_enum channelx);
void dma_struct_para_init(dma_parameter_struct *init_struct);
void dma_init(uint32_t dma_periph, dma_channel_enum channelx, dma_parameter_struct *init_struct);
void dma_circulation_enable(uint32_t dma_periph, dma_channel_enum channelx);
void dma_channel_enable(uint32_t dma_periph, dma_channel_enum channelx);
void dma_channel_disable(uint32_t dma_periph, dma_channel_enum channelx);
void dma_transfer_number_config(uint32_t dma_periph, dma_channel_enum channelx, uint32_t number);
uint32_t dma_transfer_number_get(uint32_t dma_periph, dma_channel_enum channelx);
void     dma_flag_clear(uint32_t dma_periph, dma_channel_enum channelx, uint32_t flag);
void     dma_interrupt_enable(uint32_t dma_periph, dma_channel_enum channelx, uint32_t source);
void     dma_interrupt_disable(uint32_t dma_periph, dma_channel_enum channelx, uint32_t source);
FlagStatus
dma_interrupt_flag_get(uint32_t dma_periph, dma_channel_enum channelx, uint32_t int_flag);
void dma_interrupt_flag_clear(uint32_t dma_periph, dma_channel_enum channelx, uint32_t int_flag);

/* Test-only hook: set the value dma_transfer_number_get returns (the
 * "remaining" countdown), so the write-index math in adc_stream_write_
 * index resolves to a safe, in-range value without a real DMA. */
void     mock_dma_set_remaining(uint32_t dma_periph, dma_channel_enum channelx, uint32_t remaining);
void     mock_dma_reset(void);
void     mock_dma_set_disable_hold(uint32_t dma_periph, dma_channel_enum channelx, bool hold);
uint32_t mock_dmamux_request_get(uint32_t channel);
void     mock_dma_set_interrupt_flag(uint32_t         dma_periph,
                                     dma_channel_enum channelx,
                                     uint32_t         flag,
                                     FlagStatus       state);

/* Strong ISR definitions supplied by the production adc_stream.c under
 * test, not a vendor-header interface. */
void DMA0_Channel0_IRQHandler(void);
void DMA1_Channel0_IRQHandler(void);
/* Burst-read completion IRQs, supplied by the production adc.c: converter slot
 * n (ADC<n>) owns DMA1 CH(n+1). */
void DMA1_Channel1_IRQHandler(void);
void DMA1_Channel2_IRQHandler(void);
void DMA1_Channel3_IRQHandler(void);
void DMA1_Channel4_IRQHandler(void);

/* Cortex-M33 DWT cycle counter, as far as the burst time bounds need it: a
 * free-running CYCCNT the test sets directly (mock_dwt_cycles) and that
 * additionally advances by mock_dwt_step on every read, so a bounded spin on it
 * terminates on the host.  `DWT->CYCCNT` is a read of that model. */
typedef struct {
	volatile uint32_t CTRL;
	volatile uint32_t CYCCNT;
} DWT_Type;
typedef struct {
	volatile uint32_t DEMCR;
} CoreDebug_Type;
#define DWT_CTRL_CYCCNTENA_Msk     (1u << 0)
#define CoreDebug_DEMCR_TRCENA_Msk (1u << 24)
DWT_Type       *mock_dwt_ptr(void);
CoreDebug_Type *mock_coredebug_ptr(void);
#define DWT       (mock_dwt_ptr())
#define CoreDebug (mock_coredebug_ptr())
/* The counter only runs while DEMCR.TRCENA and DWT_CTRL.CYCCNTENA are both set,
 * as on the part; a test clears them to model a debugger detach. */
extern uint32_t mock_dwt_cycles;      /* the counter */
extern uint32_t mock_dwt_step;        /* added after every CYCCNT read */
extern uint32_t bridge_core_clock_hz; /* defined here: init.c is not linked */

/* Test-only: called from adc_software_trigger_enable() (after the usual EOC
 * model).  Lets a test play the hardware finishing a burst -- fill the DMA
 * destination, raise FTF, run the IRQ -- or leave it to run later by hand. */
void mock_adc_set_trigger_hook(mock_hook_t hook);
/* One-shot callback from dma_transfer_number_get(), after the old count is
 * snapshotted but before it is returned. Models an ISR pre-empting the DSP
 * pump after owner commit and before its first data-plane mutation. */
void mock_dma_set_transfer_get_hook(mock_hook_t hook);

/* ------------------------------------------------------------------ */
/* RCU -- every clock-gate call is a no-op tag; only logged.           */
/* ------------------------------------------------------------------ */

#define RCU_DMAMUX  0u
#define RCU_DMA0    1u
#define RCU_DMA1    2u
#define RCU_TRIGSEL 3u
#define RCU_TIMER5  4u
#define RCU_TIMER6  5u
#define RCU_FAC     6u
#define RCU_FFT     7u
typedef uint32_t rcu_periph_enum;
void             rcu_periph_clock_enable(uint32_t periph_clk);

/* ------------------------------------------------------------------ */
/* TRIGSEL -- routing only, no register semantics needed by the tests. */
/* ------------------------------------------------------------------ */

typedef enum {
	TRIGSEL_OUTPUT_ADC0_ROUTRG,
	TRIGSEL_OUTPUT_ADC1_ROUTRG,
	TRIGSEL_OUTPUT_ADC2_ROUTRG,
	TRIGSEL_OUTPUT_ADC3_ROUTRG
} trigsel_periph_enum;

typedef enum { TRIGSEL_INPUT_TIMER5_TRGO0, TRIGSEL_INPUT_TIMER6_TRGO0 } trigsel_source_enum;

void trigsel_init(trigsel_periph_enum target_periph, trigsel_source_enum trigger_source);

/* ------------------------------------------------------------------ */
/* TIMER -- pacing only, no register semantics needed by the tests.    */
/* ------------------------------------------------------------------ */

#define TIMER5                    0u
#define TIMER6                    1u
#define TIMER_TRI_OUT0_SRC_UPDATE 0u

typedef struct {
	uint16_t prescaler;
	uint16_t period;
} timer_parameter_struct;

void timer_deinit(uint32_t timer_periph);
void timer_struct_para_init(timer_parameter_struct *initpara);
void timer_init(uint32_t timer_periph, timer_parameter_struct *initpara);
void timer_master_output0_trigger_source_select(uint32_t timer_periph, uint32_t outrigger);
void timer_enable(uint32_t timer_periph);
void timer_disable(uint32_t timer_periph);

/* ------------------------------------------------------------------ */
/* NVIC -- logged only.                                                */
/* ------------------------------------------------------------------ */

typedef enum {
	DMA0_Channel0_IRQn = 0,
	DMA1_Channel0_IRQn = 1,
	DMA1_Channel1_IRQn = 2,
	DMA1_Channel2_IRQn = 3,
	DMA1_Channel3_IRQn = 4,
	DMA1_Channel4_IRQn = 5
} IRQn_Type;

void nvic_irq_enable(IRQn_Type nvic_irq,
                     uint8_t   nvic_irq_pre_priority,
                     uint8_t   nvic_irq_sub_priority);
void nvic_irq_disable(IRQn_Type nvic_irq);

/* ------------------------------------------------------------------ */
/* FAC -- the DSP filter block.  adc_stream.c's #496 pump code must    */
/* link; the gh#35 decode tests capture the words the production code  */
/* hands to fac_fixed_buffer_preload() / fac_function_config(), so the */
/* mock records them instead of discarding them.                       */
/* Lifecycle hooks let a test model an ISR preempting the base-level  */
/* pump during initial configuration.                                  */
/* ------------------------------------------------------------------ */

typedef void (*mock_dsp_init_hook_t)(void);

#define FAC_THRESHOLD_1 0u
#define FAC_CP_ENABLE   1u
/* Real vendor encodings (gd32g5x3_fac.h): FUN sits at PARACFG[30:24], EXE at
 * bit 31, so the mock's FAC_PARACFG models the same register the silicon does
 * (gh#306 -- an empty load leaves EXE set and nothing after it latches). */
#define PARACFG_FUN(v)         ((uint32_t)(v) << 24)
#define FUNC_LOAD_X0           PARACFG_FUN(1)
#define FUNC_LOAD_X1           PARACFG_FUN(2)
#define FUNC_CONVO_FIR         PARACFG_FUN(8)
#define FUNC_IIR_DIRECT_FORM_1 PARACFG_FUN(9)
#define FAC_PARACFG_FUN        ((uint32_t)0x7F000000u)
#define FAC_PARACFG_EXE        ((uint32_t)0x80000000u)
#define FAC_PARACFG            mock_fac_paracfg
#define FAC_FLAG_X0BFF         ((uint32_t)(1u << 0))
#define FAC_FLAG_YBEF          ((uint32_t)(1u << 1))
#define FAC_FLAG_STEF          ((uint32_t)(1u << 2))
#define FAC_FLAG_GSTEF         ((uint32_t)(1u << 3))

typedef struct {
	uint8_t  coeff_addr;
	uint8_t  coeff_size;
	uint8_t  input_addr;
	uint8_t  input_size;
	uint8_t  output_addr;
	uint8_t  output_size;
	uint32_t input_threshold;
	uint32_t output_threshold;
	uint32_t clip;
	uint32_t func;
	uint8_t  ipp;
	uint8_t  ipq;
	uint8_t  ipr;
} fac_parameter_struct;

typedef struct {
	const int16_t *coeffb_ctx;
	uint8_t        coeffb_size;
	const int16_t *coeffa_ctx;
	uint8_t        coeffa_size;
	const int16_t *input_ctx;
	uint8_t        input_size;
	const int16_t *output_ctx;
	uint8_t        output_size;
} fac_fixed_data_preload_struct;

/* ---- gh#35 capture surface (reset by mock_seq_reset) ----------------- */
#define MOCK_FAC_MAX_COEFFS 64
extern int16_t  mock_fac_coeffb[MOCK_FAC_MAX_COEFFS]; /* last preload B vector */
extern uint8_t  mock_fac_coeffb_size;
extern int16_t  mock_fac_coeffa[MOCK_FAC_MAX_COEFFS]; /* last preload A vector */
extern uint8_t  mock_fac_coeffa_size;
extern uint32_t mock_fac_func;        /* last fac_function_config() func */
extern uint8_t  mock_fac_ipr;         /* last fac_function_config() ipr */
extern int16_t  mock_fac_last_write;  /* last fac_fixed_data_write() operand */
extern int16_t  mock_fac_read_value;  /* what fac_fixed_data_read() returns */
extern uint32_t mock_fac_flags;       /* settable; bits are FAC_FLAG_* */
extern uint32_t mock_fac_paracfg;     /* modelled FAC_PARACFG (gh#306) */
extern uint32_t mock_fac_y_pending;   /* output words waiting in Y */
extern uint32_t mock_fac_y_per_write; /* outputs produced per X0 write (default 1) */
extern bool     mock_fac_load_wedge;  /* X1 load never completes (EXE sticks) */

void       fac_deinit(void);
void       fac_struct_para_init(fac_parameter_struct *fac_parameter);
void       fac_init(fac_parameter_struct *fac_parameter);
void       fac_fixed_data_preload_init(fac_fixed_data_preload_struct *init_struct);
void       fac_fixed_buffer_preload(fac_fixed_data_preload_struct *init_struct);
void       fac_function_config(fac_parameter_struct *fac_parameter);
void       fac_start(void);
void       fac_stop(void);
void       fac_fixed_data_write(int16_t data);
int16_t    fac_fixed_data_read(void);
FlagStatus fac_flag_get(uint32_t flag);

/* hal/gd32/fac_inline.h replaces the three FAC data-plane calls in the pump
 * with direct FAC_STAT / FAC_WDATA_INT / FAC_RDATA_INT accesses.  A store to
 * a plain variable cannot drive this mock's Y-buffer model, so the mock claims
 * that header's include guard and routes the same helper names through the
 * vendor-named functions above.  Each real helper is the vendor function's
 * body, so routing through the vendor function is the same behaviour. */
#define GD32_BRIDGE_HAL_GD32_FAC_INLINE_H
static inline FlagStatus fac_flag_get_inline(uint32_t flag)
{
	return fac_flag_get(flag);
}
static inline void fac_fixed_data_write_inline(int16_t data)
{
	fac_fixed_data_write(data);
}
static inline int16_t fac_fixed_data_read_inline(void)
{
	return fac_fixed_data_read();
}

/* Raise FAC_FLAG_X0BFF once `writes` more fac_fixed_data_write() calls have run. */
void mock_fac_set_write_hook_after(uint32_t writes);
void mock_fac_set_init_hook(mock_dsp_init_hook_t hook);

/* ------------------------------------------------------------------ */
/* FFT -- the spectrum block. The completion flag is controllable so */
/* the session-lifecycle regression can publish one synthetic frame.  */
/* ------------------------------------------------------------------ */

#define FFT_MODE           0u
#define FFT_DOWNSAMPLE_1   0u
#define FFT_IM_ZERO        0u
#define FFT_WINDOW_ENABLE  1u
#define FFT_WINDOW_DISABLE 0u
#define FFT_POINT_32       0u
#define FFT_POINT_64       1u
#define FFT_POINT_128      2u
#define FFT_POINT_256      3u
#define FFT_FLAG_CCF       ((uint32_t)(1u << 0))

typedef struct {
	uint32_t mode_sel;
	uint32_t point_num;
	uint32_t downsamp_sel;
	uint32_t image_source;
	uint32_t real_addr;
	uint32_t image_addr;
	uint32_t output_addr;
	uint32_t window_enable;
	uint32_t window_addr;
} fft_parameter_struct;

void       fft_deinit(void);
void       fft_struct_para_init(fft_parameter_struct *fft_parameter);
void       fft_init(fft_parameter_struct *fft_parameter);
void       fft_calculation_start(void);
FlagStatus fft_flag_get(uint32_t flag);
void       mock_fft_set_flag(FlagStatus status);
void       mock_fft_set_init_hook(mock_dsp_init_hook_t hook);
/* One-shot callback after fft_flag_get() snapshots the completion flag.
 * Models teardown during the pump's interruptible hardware wait. */
void mock_fft_set_poll_hook(mock_hook_t hook);
/* real_addr from the last fft_init(): the address of the pump's FFT input
 * buffer, so a test can read what the pump fed the transform.  The vendor
 * field is a uint32_t, so this is a usable pointer only in a non-PIE host
 * build (test_adc_seq / test_adc_seq_timing link with -no-pie). */
extern uint32_t mock_fft_real_addr;

/* ---- CMSIS core intrinsics -------------------------------------------- *
 *
 * hal/gd32/bridge_critical.h pulls "gd32g5x3.h" purely to reach these
 * three, and hal/gd32/adc.c includes it for the #133 per-converter
 * ownership interlock's test-and-set.  On the real part they lower to
 * single MRS / CPSID i / MSR instructions; the vendor header gets them
 * from core_cm33.h, which this mock does not model.
 *
 * Models the nesting-safe PRIMASK protocol so runtime RCU clock writes can
 * prove they happen under the shared critical-section primitive. A one-shot
 * hook on __get_PRIMASK() lets lifecycle tests inject an ISR immediately
 * before a chosen critical section; callbacks are never fired after
 * __disable_irq(), where an interrupt would be impossible on silicon. */
static inline uint32_t __get_PRIMASK(void)
{
	return mock_irq_get_primask();
}

static inline void __disable_irq(void)
{
	mock_primask = 1u;
}

static inline void __set_PRIMASK(uint32_t primask)
{
	mock_primask = primask;
}

#endif /* GD32_BRIDGE_MOCK_GD32G5X3_H */
