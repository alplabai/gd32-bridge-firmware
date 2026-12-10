/*
 * Copyright 2026 Alp Lab AB
 * SPDX-License-Identifier: Apache-2.0
 *
 * GD32G5x3 bridge HAL backend -- PWM output.
 * Split move-only from hal/bridge_hw_gd32.c (fw v0.2.8); see
 * hal/gd32/init.c for the backend-wide implementation notes.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bridge_hw.h"
#include "gd32g5x3.h"

#include "bridge_critical.h"
#include "gd32_common.h"
#include "pwm_internal.h"
#include "timer_sync_master.h"
#include "pwm_ownership.h"
#include "pwm_preload_transaction.h"

/* ----------------------------------------------------------------- */
/* PWM channels (TIMER0 + TIMER7).                                    */
/* ----------------------------------------------------------------- */

/* E1M PWM channel -> GD32 (timer, channel, output kind, pad, AF).
 * Sourced from alp-sdk `metadata/e1m_modules/v2n/gd32-io-mcu-map.tsv` for the
 * pad column; AF + timer-channel from the GD32G553xx Datasheet Rev2.0
 * Tables 2-10..2-13 (pin alternate-function summary).
 *
 *   PWM0  PA11  TIMER0_MCH0 (complement.) AF6
 *   PWM1  PB1   TIMER0_MCH2 (complement.) AF6
 *   PWM2  PB14  TIMER0_MCH1 (complement.) AF6
 *   PWM3  PC5   TIMER0_MCH3 (complement.) AF6
 *   PWM4  PC10  TIMER7_MCH0               AF4
 *   PWM5  PC11  TIMER7_MCH1               AF4
 *   PWM6  PC12  TIMER7_MCH2               AF4
 *   PWM7  PD0   TIMER7_MCH3               AF6
 *
 * Every PWM rides a distinct TIMER channel's complementary output,
 * so per-channel duty cycles are fully independent.  Each channel's
 * main output (CHx) is unused on V2N -- only the complementary
 * (CHxN) pad sits on the E1M PWM connector.
 *
 * Periods are SHARED across all PWMs of the same timer (TIMER0:
 * PWM0..3; TIMER7: PWM4..7) because each TIMER has one ARR.  The
 * per-channel `bridge_hw_pwm_set` body updates the timer's ARR every
 * call -- last write wins.  In typical V2N use the host sets the
 * same period across each group so this doesn't surface. */

const gd32_pwm_ch_t pwm_channels[] = {
	[0] = { TIMER0, TIMER_CH_0, true, GPIOA, GPIO_PIN_11, GPIO_AF_6 },
	[1] = { TIMER0, TIMER_CH_2, true, GPIOB, GPIO_PIN_1, GPIO_AF_6 },
	[2] = { TIMER0, TIMER_CH_1, true, GPIOB, GPIO_PIN_14, GPIO_AF_6 },
	[3] = { TIMER0, TIMER_CH_3, true, GPIOC, GPIO_PIN_5, GPIO_AF_6 },
	[4] = { TIMER7, TIMER_CH_0, true, GPIOC, GPIO_PIN_10, GPIO_AF_4 },
	[5] = { TIMER7, TIMER_CH_1, true, GPIOC, GPIO_PIN_11, GPIO_AF_4 },
	[6] = { TIMER7, TIMER_CH_2, true, GPIOC, GPIO_PIN_12, GPIO_AF_4 },
	[7] = { TIMER7, TIMER_CH_3, true, GPIOD, GPIO_PIN_0, GPIO_AF_6 },
};
_Static_assert(sizeof(pwm_channels) / sizeof(pwm_channels[0]) == PWM_CHANNEL_COUNT,
               "pwm_channels size must match PWM_CHANNEL_COUNT");

/* No read-back cache: bridge_hw_pwm_get reads CAR/CHxCV straight from
 * the timer so the host sees what the silicon is actually generating,
 * never a software echo of its own request (silicon lesson 2026-06-04:
 * a cache echo "verified" PWM for weeks while the pads were idle). */

/* Re-derive the 1 us prescaler from the live core clock after a successful
 * HXTAL switch (215.04 MHz -> /215; the boot value /216 would run 0.44% slow).
 * Both timers are idle: the switch is refused while any PWM channel is claimed. */
void pwm_timers_resync(void)
{
	timer_prescaler_config(
	    TIMER0, (uint16_t)bridge_timer_prescaler(1000000u), TIMER_PSC_RELOAD_NOW);
	timer_prescaler_config(
	    TIMER7, (uint16_t)bridge_timer_prescaler(1000000u), TIMER_PSC_RELOAD_NOW);
}

/* Per-timer init.  Called once per peripheral from bridge_hw_init();
 * Advanced timers need timer_primary_output_config(ENABLE) before any
 * output pin actually drives (vs basic timers, where the channel
 * enable is sufficient). */
void pwm_timer_init(uint32_t periph)
{
	timer_parameter_struct ip;
	timer_struct_para_init(&ip);
	ip.prescaler         = (uint16_t)bridge_timer_prescaler(1000000u); /* 1 us tick */
	ip.alignedmode       = TIMER_COUNTER_EDGE;
	ip.counterdirection  = TIMER_COUNTER_UP;
	ip.period            = PWM_TIMER_ARR_MAX; /* 65.5 ms default; per-set */
	ip.clockdivision     = TIMER_CKDIV_DIV1;
	ip.repetitioncounter = 0u;
	timer_deinit(periph);
	timer_init(periph, &ip);
	/* Auto-reload shadow: TIMERx_CAR writes land in the preload register
	 * only and transfer to the active reload at the next update event
	 * (User Manual Rev1.2 p.575-576, Fig 23-5 / 23-7) instead of hitting
	 * the live comparator mid-period -- see bridge_hw_pwm_set for the
	 * glitch this prevents. */
	timer_auto_reload_shadow_enable(periph);
	timer_primary_output_config(periph, ENABLE);
	timer_enable(periph);
}

/* #129: how a one-shot is armed, and why it needs tracking.
 *
 * Single-pulse mode halts the counter at the next update event, and that
 * update RELOADS CNT to 0.  In PWM0 (output active while CNT < CHxCV)
 * every CHxCV >= 1 therefore reads as active at CNT == 0, so the halted
 * one-shot parks its pad at the ACTIVE level and stays there until some
 * later bridge_hw_pwm_set -- the exact failure a one-shot exists to
 * prevent.  No choice of ARR/CHxCV fixes that in PWM0: CHxCV == 0 emits
 * no pulse at all, and any other value is active at CNT == 0.
 *
 * PWM1 inverts the comparison (inactive while CNT < CHxCV), so the same
 * halt-at-CNT-0 leaves the pad INACTIVE.  The pulse is then the window
 * between the compare match and the reload:
 *     delay  = CHxCV ticks (pad inactive)
 *     pulse  = ARR - CHxCV + 1 ticks (pad active)
 * With CHxCV fixed at PWM_ONE_SHOT_DELAY_TICKS and ARR = pulse_us, that
 * is a 1 us lead-in followed by exactly pulse_us of active output, then a
 * clean return to idle.
 *
 * The mode is per-channel state that outlives the call, so it is tracked:
 * bridge_hw_pwm_set restores PWM0 (alongside the SPM clear it already
 * does) and bridge_hw_pwm_get has to invert its duty arithmetic while a
 * channel is still in the one-shot mode, or it reports the lead-in as the
 * pulse width. */
#define PWM_ONE_SHOT_DELAY_TICKS 1u

static volatile bool pwm_one_shot[PWM_CHANNEL_COUNT];

/* Per-channel init.  Sets PWM mode 0 (output high while counter <
 * compare) and 0 duty -- HW pad sits low until the host issues a
 * bridge_hw_pwm_set with a non-zero duty. */
void pwm_channel_init(const gd32_pwm_ch_t *ch)
{
	timer_oc_parameter_struct oc;
	timer_channel_output_struct_para_init(&oc);
	if (ch->complement) {
		oc.outputstate  = TIMER_CCX_DISABLE;
		oc.outputnstate = TIMER_CCXN_ENABLE;
	} else {
		oc.outputstate  = TIMER_CCX_ENABLE;
		oc.outputnstate = TIMER_CCXN_DISABLE;
	}
	oc.ocpolarity   = TIMER_OC_POLARITY_HIGH;
	oc.ocnpolarity  = TIMER_OCN_POLARITY_HIGH;
	oc.ocidlestate  = TIMER_OC_IDLE_STATE_LOW;
	oc.ocnidlestate = TIMER_OCN_IDLE_STATE_LOW;
	timer_channel_output_config(ch->periph, ch->channel, &oc);
	timer_channel_output_pulse_value_config(ch->periph, ch->channel, 0u);
	timer_channel_output_mode_config(ch->periph, ch->channel, TIMER_OC_MODE_PWM0);
	/* Compare shadow: TIMERx_CHxCV writes land in the preload register
	 * only and transfer to the active compare at the next update event
	 * (User Manual Rev1.2 p.649, CH0COMSEN) instead of the live
	 * comparator -- the manual permits leaving this disabled only in
	 * single-pulse mode, and this channel also runs continuous PWM. */
	timer_channel_output_shadow_config(ch->periph, ch->channel, TIMER_OC_SHADOW_ENABLE);
	/* This function is the one place PWM0 is (re-)asserted from scratch,
     * so it owns clearing the one-shot mode shadow (#129).  Both callers
     * -- bridge_hw_init at boot and pwm_capture.c's full output-stage
     * restore at capture end -- pass &pwm_channels[i], so recovering the
     * index by pointer arithmetic keeps the invariant "hardware is in
     * PWM0 <=> pwm_one_shot[] is false" true without either caller having
     * to know the shadow exists.  Without this, a one-shot followed by a
     * capture session would leave the flag set while the hardware was
     * back in PWM0, and bridge_hw_pwm_get would invert its arithmetic
     * against a channel that is no longer inverted.
     *
     * Note the mode write above is NOT affected by the compare preload
     * just enabled: CHxCOMSEN preloads the compare VALUE only, and this
     * tree sets no CTL1.CCPC anywhere, so OCxM takes effect immediately. */
	const size_t idx = (size_t)(ch - pwm_channels);
	if (idx < PWM_CHANNEL_COUNT) {
		pwm_one_shot[idx] = false;
	}
}

/* Sticky per-TIMER counter-alignment mode set by bridge_hw_pwm_configure.
 * Index 0 = TIMER0 (PWM0..3), index 1 = TIMER7 (PWM4..7); value is the
 * wire align_mode (0 edge / 1 center-up / 2 center-down / 3 center-both,
 * matching alp_pwm_align_t).  CAM is a timer-wide field shared by every
 * channel on the timer, so this is per-timer, not per-channel:
 * last-write-wins across sibling channels (documented in the protocol
 * spec).  bridge_hw_pwm_set / _get read it to convert between commanded
 * period/duty and the ARR/compare ticks, because a center-aligned
 * counter runs 0->ARR->0 (period == 2*ARR ticks) where an edge-aligned
 * counter runs 0->ARR (period == ARR+1 ticks). */
/* `volatile` on both shadows (#134): each is written from one transport
 * ISR and read from the other, at NVIC group priorities 1 and 2, so the
 * compiler has no reason to reload either across a call.  Today nothing
 * exposes the miss because the build sets no -O at all (#26) -- that is
 * luck, not design, and PR #106 pins -Os. */
static volatile uint8_t pwm_align_mode[2];

/* A claimed channel has a continuous PWM output or an active capture
 * session.  TIMERx_CTL0.SPM and TIMERx_CAR are timer-wide, so a one-shot
 * must not alter them while any sibling owns the same timer. */
static volatile uint8_t pwm_timer_claims[2];

bool bridge_pwm_claims_active(void)
{
	return (pwm_timer_claims[0] | pwm_timer_claims[1]) != 0u;
}

/* TIMER base -> pwm_align_mode index. */
static uint8_t pwm_timer_index(uint32_t periph)
{
	/* The ternary's operands are the unsigned-int constants 0u/1u
	 * (usual arithmetic conversions promote the whole expression to
	 * unsigned int before the narrowing return), so -Wconversion can't
	 * see that only 0 or 1 ever reaches this uint8_t return. Both fit;
	 * the cast is a no-op at runtime, added only to satisfy the warning
	 * (#109 TODO). */
	return (uint8_t)((periph == TIMER0) ? 0u : 1u);
}

bool pwm_any_claimed(void)
{
	return (pwm_timer_claims[0] | pwm_timer_claims[1]) != 0u;
}

void pwm_channel_claim(uint8_t channel)
{
	if (channel >= PWM_CHANNEL_COUNT) return;
	const uint8_t  idx  = pwm_timer_index(pwm_channels[channel].periph);
	const uint32_t sect = bridge_irq_lock();
	pwm_timer_claims[idx] |= pwm_timer_channel_bit(channel);
	bridge_irq_unlock(sect);
}

void pwm_channel_release(uint8_t channel)
{
	if (channel >= PWM_CHANNEL_COUNT) return;
	const uint8_t  idx  = pwm_timer_index(pwm_channels[channel].periph);
	const uint32_t sect = bridge_irq_lock();
	pwm_timer_claims[idx] &= (uint8_t)~pwm_timer_channel_bit(channel);
	bridge_irq_unlock(sect);
}

typedef struct {
	const gd32_pwm_ch_t *ch;
	uint32_t             arr;
	uint32_t             compare;
} pwm_preload_load_t;

/* This is the entire callback passed to pwm_preload_transaction(): keeping
 * the CAR/CHxCV preload writes and their software-mirror publication in one
 * callback makes it impossible for a future edit to accidentally put one
 * outside the UPDIS boundary (#177). */
static void pwm_preload_load(void *context)
{
	const pwm_preload_load_t *load = context;
	timer_autoreload_value_config(load->ch->periph, load->arr);
	timer_channel_output_pulse_value_config(load->ch->periph, load->ch->channel, load->compare);
	pwm_car_shadow_defer(load->ch->periph, load->arr);
}

bool pwm_channel_center_aligned(uint8_t channel)
{
	const gd32_pwm_ch_t *ch = &pwm_channels[channel];
	return pwm_align_mode[pwm_timer_index(ch->periph)] != 0u;
}

int pwm_apply_counter_values(uint8_t channel, uint32_t arr, uint32_t compare)
{
	const gd32_pwm_ch_t *ch = &pwm_channels[channel];

	/* Snapshot CEN before the write block below decides whether to
	 * force a software update event.  Read here, before anything in
	 * this function touches CTL0, so it reflects the timer's state as
	 * this call found it. */
	const bool was_running = (TIMER_CTL0(ch->periph) & (uint32_t)TIMER_CTL0_CEN) != 0u;

	/* A halted timer needs UPG to promote its new ARR/compare preload.
	 * TIMER_TRI_OUT0_SRC_UPDATE exposes that forced event to a configured
	 * sync slave (#89), so guard the whole destructive sequence against a
	 * route being enabled between this check and UPG.  A running PWM_SET
	 * never forces UPG and remains valid for a sync master.  The guard
	 * precedes every register write below so BUSY leaves the timer
	 * unchanged. */
	uint32_t sync_guard = 0u;
	if (!was_running) {
		sync_guard = bridge_irq_lock();
		if (!timer_sync_forced_update_allowed(pwm_timer_index(ch->periph))) {
			bridge_irq_unlock(sync_guard);
			return BRIDGE_HW_ERR_BUSY;
		}
	}

	/* Claim before changing the timer-wide mode or reload.  A higher-priority
	 * transport ISR can then only see this channel as live and will refuse a
	 * sibling one-shot instead of disrupting this partially-programmed PWM.
	 * Range/duty validation already ran in pwm_set.c, so every call that
	 * reaches here goes on to program the timer. */
	pwm_channel_claim(channel);
	/* Clear OPM if a prior bridge_hw_pwm_single_pulse left the timer
     * in one-pulse mode -- per the contract, a subsequent PWM_SET
     * returns the channel (and any other channels on the same timer)
     * to continuous output. */
	timer_single_pulse_mode_config(pwm_channels[channel].periph, TIMER_SP_MODE_REPETITIVE);
	/* ...and restore PWM0 if that one-shot also left the channel in the
     * inverted compare mode it needs to return the pad to idle (#129).
     * Same contract clause as the SPM clear above: a PWM_SET returns the
     * channel to continuous output, which has to include the sense of the
     * comparison, not just the halt behaviour.  Unconditional rather than
     * guarded on pwm_one_shot[]: re-asserting the mode a channel is
     * already in is a plain register write with no edge, and it also
     * repairs a channel left in PWM1 by anything this array did not see. */
	timer_channel_output_mode_config(
	    pwm_channels[channel].periph, pwm_channels[channel].channel, TIMER_OC_MODE_PWM0);
	pwm_one_shot[channel] = false;

	/* Updates ALL channels of the same timer -- the contract documents
	 * this shared-ARR constraint.  CHxCOMSEN + ARSE are enabled
	 * (pwm_channel_init / pwm_timer_init, #43) so the two writes below
	 * land in the preload register only and transfer to the live
	 * comparator at this timer's own next update event (User Manual
	 * Rev1.2 p.575-576 Fig 23-5/23-7 auto-reload shadow timing; p.649
	 * CH0COMSEN).  That is exactly the glitch-free behaviour #43 asked
	 * for, and on a channel already running cleanly mid-period it is
	 * also the ONLY acceptable behaviour: forcing a software update
	 * event here resets CNT to 0 (p.645) and restarts the period on
	 * every single PWM_SET call, and because ARR/CTL0/CEN are
	 * timer-wide it re-phases every sibling channel on the timer too --
	 * a guaranteed full-period glitch strictly worse than the rare
	 * runt/stretch #43 set out to fix (PR #82 review).
	 *
	 * The one case that genuinely needs a forced transfer is #8's
	 * recovery path: a prior bridge_hw_pwm_single_pulse leaves the
	 * timer HALTED -- hardware clears CEN at the one-shot's own update
	 * event (p.617-618) -- with no future overflow ever pending to
	 * promote the shadow.  was_running (snapshotted above, before this
	 * function's own SPM clear or these writes could change anything)
	 * distinguishes the two: force UPG only when the timer was NOT
	 * running, i.e. exactly the halted-by-single-pulse case.  (SPM
	 * itself isn't checked here as a second signal: the SPM clear a few
	 * lines above already runs unconditionally on every call, so by
	 * this point SPM always reads REPETITIVE regardless of the prior
	 * state -- CEN is the one bit that still reflects how this call
	 * found the timer.)
	 *
	 * Gating this couples to hal/gd32/pwm_capture.c: it can no longer
	 * infer promotion from a raw TIMER_CAR read (ambiguous once a
	 * second write lands before the first is confirmed promoted, #82
	 * review round 2), so this call hands the outcome over explicitly
	 * via pwm_car_shadow_defer/_commit below rather than leaving
	 * pwm_capture.c to reconstruct it after the fact. */
	if (was_running) {
		/* A natural update is asynchronous to this ISR, so masking only
		 * transport interrupts cannot make these shadow writes coherent.
		 * The bounded transaction adds CTL0.UPDIS until both preloads and
		 * the capture-side pending-CAR handoff are complete; it then puts
		 * UPDIS back exactly as this caller found it.  No UPG is generated
		 * and CNT is never reset on this normal running path (#177). */
		pwm_preload_load_t load = { .ch = ch, .arr = arr, .compare = compare };
		pwm_preload_transaction(ch->periph, pwm_preload_load, &load);
	} else {
		timer_autoreload_value_config(ch->periph, arr);
		timer_channel_output_pulse_value_config(ch->periph, ch->channel, compare);
		/* #89: the sync guard above refused this path on a live TRGO0 master. */
		timer_event_software_generate(ch->periph, TIMER_EVENT_SRC_UPG);
		pwm_car_shadow_commit(ch->periph, arr);
	}
	timer_enable(ch->periph); /* idempotent if already running; re-arms
	                            * CEN after a prior single-pulse left it
	                            * clear (#8) */
	if (!was_running) bridge_irq_unlock(sync_guard);
	return BRIDGE_HW_OK;
}

/* PWM_SET period 0: release the channel.  Compare 0 in PWM0 holds the pad at
 * its idle low level (the boot default); the shared ARR is kept as-is so
 * sibling channels keep their period.  Going through
 * pwm_apply_counter_values reuses its TIMER_SYNC master guard (BUSY, no state
 * change), PRIMASK locking, OPM/PWM1 leftover clear and the forced transfer
 * a one-shot-halted timer needs, then the claim is dropped so a sibling
 * bridge_hw_pwm_single_pulse is allowed again.
 * ponytail: the counter keeps running after the last release (pad stays low);
 * single_pulse halts it itself when it takes over the timer. */
int pwm_channel_stop(uint8_t channel)
{
	if (channel >= PWM_CHANNEL_COUNT) return BRIDGE_HW_ERR_RANGE;
	const uint32_t car = TIMER_CAR(pwm_channels[channel].periph) & PWM_TIMER_ARR_MAX;
	const int      rv  = pwm_apply_counter_values(channel, car, 0u);
	if (rv != BRIDGE_HW_OK) return rv;
	pwm_channel_release(channel);
	return BRIDGE_HW_OK;
}

int bridge_hw_pwm_get(uint8_t channel, uint32_t *period_ns, uint32_t *duty_ns)
{
	if (period_ns == 0 || duty_ns == 0) return BRIDGE_HW_ERR_INVAL;
	*period_ns = 0u;
	*duty_ns   = 0u;
	if (channel >= PWM_CHANNEL_COUNT) return BRIDGE_HW_ERR_RANGE;

	const gd32_pwm_ch_t *ch = &pwm_channels[channel];

	/* Hardware read-back: convert the live CAR/CHxCV ticks to ns at
     * the fixed 1 us tick.  This reports what the pad is actually
     * doing -- including the shared-period reality (one ARR per
     * timer: a PWM_SET on a sibling channel moves this channel's
     * reported period too) and the boot default (65.536 ms period,
     * 0 duty) before the first PWM_SET.  CHxCV can legitimately read
     * ARR + 1 (a pre-#129 single-pulse programmed compare past the
     * period); clamp so duty never reports > period.
     *
     * The tick->ns conversion mirrors bridge_hw_pwm_set's alignment
     * math: edge-aligned period is CAR+1 ticks, center-aligned is
     * 2*CAR ticks (and duty 2*CV), so a channel configured
     * center-aligned reads back the same period/duty it was
     * commanded. */
	const uint32_t car = TIMER_CAR(ch->periph) & PWM_TIMER_ARR_MAX;
	uint32_t       cv  = timer_channel_capture_value_register_read(ch->periph, ch->channel);
	if (cv > car + 1u) cv = car + 1u;
	if (pwm_one_shot[channel]) {
		/* One-shot channels sit in PWM1, where CHxCV is the INACTIVE
         * lead-in and the active width is CAR - CHxCV + 1 (#129).
         * Reading CHxCV as high-time here would report a 1 us pulse for
         * every one-shot regardless of what was commanded.  One-shots are
         * always edge-aligned -- bridge_hw_pwm_single_pulse refuses a
         * center-aligned timer outright -- so there is no center variant
         * to handle. */
		*period_ns = (car + 1u) * PWM_TIMER_TICK_NS;
		*duty_ns   = (car - cv + 1u) * PWM_TIMER_TICK_NS;
		return BRIDGE_HW_OK;
	}
	if (pwm_align_mode[pwm_timer_index(ch->periph)] == 0u) {
		*period_ns = (car + 1u) * PWM_TIMER_TICK_NS;
		*duty_ns   = cv * PWM_TIMER_TICK_NS;
	} else {
		*period_ns = 2u * car * PWM_TIMER_TICK_NS;
		*duty_ns   = 2u * cv * PWM_TIMER_TICK_NS;
		if (*duty_ns > *period_ns) *duty_ns = *period_ns;
	}
	return BRIDGE_HW_OK;
}

int bridge_hw_pwm_configure(uint8_t  channel,
                            uint8_t  align_mode,
                            uint32_t dead_time_ns,
                            uint8_t  break_cfg)
{
	if (channel >= PWM_CHANNEL_COUNT) return BRIDGE_HW_ERR_RANGE;

	/* align_mode 0..3 map to CTL0.CAM (0 edge, 1 center-up, 2
	 * center-down, 3 center-both -- alp_pwm_align_t).  Reject out of
	 * range before touching hardware so a bad value leaves the timer
	 * untouched. */
	if (align_mode > 3u) return BRIDGE_HW_ERR_INVAL;

	/* dead_time_ns and break_cfg are advanced-timer features the GD32
	 * TIMER0/7 silicon HAS, but that the V2N E1M routing does not
	 * physically expose, so honouring them would be an unverifiable
	 * register write (exactly the "cache echo verified PWM while the
	 * pads were idle" trap this file warns about above):
	 *   - Dead-time is the guard gap between a channel's main (CHx) and
	 *     complementary (CHxN) outputs, but only the CHxN pad sits on
	 *     the E1M PWM connector (see the channel-map comment) -- there
	 *     is no complementary PAIR on the wire for a dead-time to act
	 *     on, so any DTCFG value is physically inert.
	 *   - The break input needs a BRK pad, and the V2N gd32-io-mcu-map
	 *     routes none -- the break logic could be armed but nothing
	 *     could ever trigger it.
	 * Both therefore return NOSUPPORT on this board (a hardware-routing
	 * limit, not an unimplemented feature); a future carrier that
	 * routes the complementary pair / a BRK pad would lift this.
	 * align_mode == 0 with both zero is still the idempotent
	 * "set-to-defaults" call and succeeds. */
	if (dead_time_ns != 0u) return BRIDGE_HW_ERR_NOTIMPL;
	if (break_cfg != 0u) return BRIDGE_HW_ERR_NOTIMPL;

	const gd32_pwm_ch_t *ch  = &pwm_channels[channel];
	const uint8_t        idx = pwm_timer_index(ch->periph);
	if (pwm_align_mode[idx] == align_mode) return BRIDGE_HW_OK; /* no change */

	/* CAM is a shared timer-wide field and the GD32 (like most STM32-
	 * lineage advanced timers) latches it only while the counter is
	 * stopped, so bracket the change in disable/enable.  This briefly
	 * halts every channel on the timer -- acceptable at config time,
	 * and last-write-wins across the sibling channels is the documented
	 * contract.  The counter value + ARR/compare survive the toggle, so
	 * a running duty resumes with the new alignment on the next
	 * update.
	 *
	 * PRESERVE the run state: a prior bridge_hw_pwm_single_pulse on a
	 * sibling channel leaves the timer HALTED (hardware clears CEN at
	 * the one-shot's update event) with SP=SINGLE and a pulse-shaped
	 * ARR/compare still latched.  Unconditionally re-enabling here would
	 * re-arm that one-shot and fire a SECOND, uncommanded pulse on the
	 * sibling pad -- an actuation with no host command.  So only
	 * re-enable if the timer was actually running when we entered. */
	static const uint32_t cam_map[4] = {
		TIMER_COUNTER_EDGE,        /* 0: edge          */
		TIMER_COUNTER_CENTER_UP,   /* 1: center-up     */
		TIMER_COUNTER_CENTER_DOWN, /* 2: center-down   */
		TIMER_COUNTER_CENTER_BOTH, /* 3: center-both   */
	};
	/* #134: this whole block is one critical section, and the shadow is
     * published INSIDE it.
     *
     * The read-modify-write below touches the WHOLE of TIMER_CTL0 to edit
     * one field, and CEN (bit 0) and SPM (bit 3) live in that same
     * register -- written by bridge_hw_pwm_set and
     * bridge_hw_pwm_single_pulse, which reach this timer from the OTHER
     * transport's ISR.  Unprotected, this happened: I2C0_EV (priority 2)
     * snapshots `ctl0` with CEN = 0 and SPM = 0; the SPI CS-EXTI handler
     * (priority 1) pre-empts and runs a single-pulse, setting SPM and
     * CEN; this side resumes and writes its stale word back, clearing
     * BOTH -- the one-shot never fires and its caller was told
     * BRIDGE_HW_OK.
     *
     * Publishing pwm_align_mode[] inside the section closes the second
     * half: it used to be written AFTER the hardware it describes, so a
     * pre-empting single_pulse could read a shadow saying "edge-aligned"
     * off a timer already switched to center-aligned and pass a guard it
     * should have failed.  Inside the section a pre-empting caller sees
     * either the old alignment consistently or the new one, never a
     * disagreement.
     *
     * The section covers a disable, one RMW, an enable and a store --
     * short enough for the CS-EXTI handler's deadline (bridge_critical.h).
     *
     * The reverse cross-transport sequence is excluded by #19's atomic
     * protocol-dispatch guard: a CS-EXTI request that pre-empts I2C is
     * answered STATUS_BUSY before either PWM handler can run. */
	const uint32_t sect        = bridge_irq_lock();
	const bool     was_running = (TIMER_CTL0(ch->periph) & (uint32_t)TIMER_CTL0_CEN) != 0u;
	timer_disable(ch->periph);
	uint32_t ctl0 = TIMER_CTL0(ch->periph);
	ctl0 &= ~(uint32_t)TIMER_CTL0_CAM;
	ctl0 |= cam_map[align_mode];
	TIMER_CTL0(ch->periph) = ctl0;
	if (was_running) timer_enable(ch->periph);
	pwm_align_mode[idx] = align_mode;
	bridge_irq_unlock(sect);
	return BRIDGE_HW_OK;
}

int bridge_hw_pwm_single_pulse(uint8_t channel, uint32_t pulse_ns)
{
	if (channel >= PWM_CHANNEL_COUNT) return BRIDGE_HW_ERR_RANGE;

	const gd32_pwm_ch_t *ch = &pwm_channels[channel];

	/* One-pulse mode is edge-aligned only.  The ARR math below assumes
	 * an up-counter (period == ARR+1 ticks); on a center-aligned timer
	 * (bridge_hw_pwm_configure) the counter runs 0->ARR->0 with an
	 * update event at BOTH crest and trough, so OPM would halt at the
	 * wrong point and the emitted pulse width would be neither
	 * `pulse_us` nor even deterministic (and the output can freeze
	 * HIGH at the halt).  Refuse rather than fire a wrong-width pulse;
	 * the host must set align_mode back to edge (0) first. */
	const uint32_t pulse_us = pulse_ns / PWM_TIMER_TICK_NS;
	if (pulse_us == 0u) return BRIDGE_HW_ERR_RANGE;
	/* ARR is the FULL one-shot window (lead-in + pulse) and it is a
     * 16-bit register, so pulse_us itself must fit: the widest one-shot
     * this timer can emit is PWM_TIMER_ARR_MAX us.  The old code clamped
     * silently to PWM_TIMER_ARR_MAX + 1 and still answered STATUS_OK --
     * success for a pulse it did not emit (#16).  Refuse instead: a
     * caller asking for 70 ms needs to be told, not to find out on a
     * scope. */
	if (pulse_us > PWM_TIMER_ARR_MAX) return BRIDGE_HW_ERR_RANGE;

	/* SPM and CAR are timer-wide.  Block interrupts for the ownership
	 * decision and the complete destructive register sequence, so a sibling
	 * cannot become live between the check and the forced update event. */
	const uint8_t  idx  = pwm_timer_index(ch->periph);
	const uint32_t sect = bridge_irq_lock();
	if (pwm_align_mode[idx] != 0u) {
		bridge_irq_unlock(sect);
		return BRIDGE_HW_ERR_NOTIMPL;
	}
	/* The preload transfer below requires a forced UPG.  While this timer
	 * is a live TRGO0 sync master, that UPG would be an unrequested slave
	 * trigger (#89); the same lock keeps an overlapping TIMER_SYNC from
	 * creating that route halfway through this sequence. */
	if (!timer_sync_forced_update_allowed(idx)) {
		bridge_irq_unlock(sect);
		return BRIDGE_HW_ERR_BUSY;
	}
	if (pwm_timer_has_sibling_claim(pwm_timer_claims[idx], channel)) {
		bridge_irq_unlock(sect);
		return BRIDGE_HW_ERR_BUSY;
	}
	/* This channel stops being continuous while the one-shot runs. */
	pwm_timer_claims[idx] &= (uint8_t)~pwm_timer_channel_bit(channel);

	/* Halt the counter before reprogramming.  A prior one-shot already
     * left CEN clear, but a running continuous PWM has not, and
     * rewriting OCxM/ARR/CHxCV underneath a live counter can emit a runt
     * edge on the pad on the way into the one-shot. */
	timer_disable(ch->periph);

	/* PWM1 -- inactive while CNT < CHxCV -- is what makes this a PULSE
     * rather than a latch (#129); see the PWM_ONE_SHOT_DELAY_TICKS
     * comment above for the full argument.  Order is load-bearing: mode
     * and values are programmed while the counter is stopped, the
     * preload is transferred, SPM is armed, and only then is the counter
     * released. */
	timer_channel_output_mode_config(ch->periph, ch->channel, TIMER_OC_MODE_PWM1);
	timer_counter_value_config(ch->periph, 0u);
	timer_autoreload_value_config(ch->periph, pulse_us);
	timer_channel_output_pulse_value_config(ch->periph, ch->channel, PWM_ONE_SHOT_DELAY_TICKS);
	pwm_one_shot[channel] = true;

	/* CHxCOMSEN + ARSE are enabled for every channel/timer
	 * (pwm_channel_init / pwm_timer_init, #43) so the two writes above
	 * land in the preload register only -- the counter still compares
	 * against whatever was active before this call until an update
	 * event transfers them (User Manual Rev1.2 p.575-576, Fig 23-5 /
	 * 23-7).  Single-pulse mode's OWN "next update event" is the one
	 * that halts CEN at the END of the pulse (p.617-618), so without
	 * forcing one here the pulse would fire using the STALE values left
	 * by whatever ran on this timer before it, not the ones just
	 * written.  Force the transfer now, before arming -- it also
	 * re-seats CNT to 0, idempotent with the reset above.
	 *
	 * This is what makes the #129 PWM1 rewrite above WORK on this
	 * branch: on the pre-merge dev the compare/auto-reload preload was
	 * disabled, so those writes were immediate and needed no UPG.  The
	 * preload this branch enables is exactly why the UPG is mandatory
	 * now -- the two changes are not independent. */
	/* #89: on a sync-master timer this also fires TRGO0, glitching a slave synced off it. */
	timer_event_software_generate(ch->periph, TIMER_EVENT_SRC_UPG);
	/* This promotion is synchronous with the forced UPG above -- tell
	 * pwm_capture.c's shadow mirror directly instead of leaving it to
	 * infer promotion from TIMER_FLAG_UP (#82 review round 2).
	 *
	 * The mirrored CAR is `pulse_us`, NOT `pulse_us - 1`: the #129
	 * rewrite changed ARR from `pulse_us - 1` (PWM0, compare past the
	 * period) to `pulse_us` (PWM1, lead-in + pulse).  Mirroring the old
	 * value here would leave pwm_capture.c's shadow one tick short of
	 * the live auto-reload after every one-shot. */
	pwm_car_shadow_commit(ch->periph, pulse_us);
	timer_single_pulse_mode_config(ch->periph, TIMER_SP_MODE_SINGLE);
	timer_enable(ch->periph);
	bridge_irq_unlock(sect);

	/* A follow-up bridge_hw_pwm_get reports the PULSE width, not the
     * lead-in: it inverts its duty arithmetic while pwm_one_shot[] is set
     * for the channel. */
	return BRIDGE_HW_OK;
}
