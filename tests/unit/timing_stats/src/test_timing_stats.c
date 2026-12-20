/* SPDX-License-Identifier: Apache-2.0
 *
 * Unit tests for the opt-in SPI timing stats (src/timing_stats.c, #104):
 * the min/max/last/count accumulator, wrap-safe deltas, and the hook wired
 * into transport_spi.c's decode path (built with -DBRIDGE_TIMING_STATS).
 */

#include <stddef.h>
#include <string.h>

#include <zephyr/ztest.h>

#include "protocol.h"
#include "timing_stats.h"
#include "transport.h"

extern uint32_t timing_stats_test_cycles;
extern uint32_t timing_stats_test_step;

static void feed(const uint8_t *b, size_t n)
{
	spi_slave_cs_low();
	for (size_t i = 0; i < n; i++) {
		spi_slave_rx_byte(b[i]);
	}
	spi_slave_cs_high();
}

ZTEST(timing_stats, test_accumulator_min_max_last_count)
{
	timing_stat_t s = { 0 };
	timing_stat_add(&s, 50u);
	zassert_equal(s.count, 1u);
	zassert_equal(s.min, 50u);
	zassert_equal(s.max, 50u);
	timing_stat_add(&s, 20u);
	timing_stat_add(&s, 90u);
	timing_stat_add(&s, 60u);
	zassert_equal(s.count, 4u);
	zassert_equal(s.min, 20u);
	zassert_equal(s.max, 90u);
	zassert_equal(s.last, 60u);
}

ZTEST(timing_stats, test_zero_cycle_first_sample_sets_min)
{
	timing_stat_t s = { 0 };
	timing_stat_add(&s, 0u);
	timing_stat_add(&s, 7u);
	zassert_equal(s.min, 0u);
	zassert_equal(s.max, 7u);
}

ZTEST(timing_stats, test_record_wraps_and_splits_stages)
{
	timing_stats_init();
	timing_stats_test_step   = 0u;
	timing_stats_test_cycles = 0xFFFFFFF0u;
	timing_stats_mark_cs_edge();
	/* crc0/crc1/disp1/end straddle the 32-bit wrap: 4, 6, 10 cycles. */
	timing_stats_record(0xFFFFFFF4u, 0xFFFFFFF8u, 0xFFFFFFFEu, 0x00000008u, 0x01u);
	zassert_equal(bridge_timing_stats.req_crc.last, 4u);
	zassert_equal(bridge_timing_stats.dispatch.last, 6u);
	zassert_equal(bridge_timing_stats.reply_stage.last, 10u);
	zassert_equal(bridge_timing_stats.total.last, 24u); /* end - cs edge */
	zassert_equal(bridge_timing_stats.cmd_last, 0x01u);
}

ZTEST(timing_stats, test_spi_transaction_is_recorded)
{
	static const uint8_t ping[] = { 0xA5, 0x00, 0x84, 0xFF };
	timing_stats_init();
	transport_spi_init();
	timing_stats_test_step = 10u;
	timing_stats_mark_cs_edge(); /* the CS-rising ISR does this on silicon */
	feed(ping, sizeof ping);
	zassert_equal(bridge_timing_stats.total.count, 1u);
	zassert_equal(bridge_timing_stats.req_crc.last, 10u);
	zassert_equal(bridge_timing_stats.dispatch.last, 10u);
	zassert_equal(bridge_timing_stats.reply_stage.last, 10u);
	zassert_equal(bridge_timing_stats.total.last, 40u);
	zassert_equal(bridge_timing_stats.cmd_last, 0x00u);

	/* A CRC-failing request is not a sample. */
	static const uint8_t bad[] = { 0xA5, 0x00, 0x00, 0x00 };
	feed(bad, sizeof bad);
	zassert_equal(bridge_timing_stats.total.count, 1u);
}

ZTEST(timing_stats, test_layout_is_108_bytes_and_layout_1_offsets_hold)
{
	timing_stats_init();
	zassert_equal(sizeof(bridge_timing_stats_t), 108u);
	zassert_equal(bridge_timing_stats.magic, TIMING_STATS_MAGIC);
	zassert_equal(bridge_timing_stats.layout, 2u);
	/* docs/timing-stats.md offsets: layout 2 appends, layout-1 fields stay put. */
	zassert_equal(offsetof(bridge_timing_stats_t, req_crc), 0x08u);
	zassert_equal(offsetof(bridge_timing_stats_t, dispatch), 0x18u);
	zassert_equal(offsetof(bridge_timing_stats_t, reply_stage), 0x28u);
	zassert_equal(offsetof(bridge_timing_stats_t, total), 0x38u);
	zassert_equal(offsetof(bridge_timing_stats_t, cmd_last), 0x48u);
	zassert_equal(offsetof(bridge_timing_stats_t, adc_pump_sample), 0x4Cu);
	zassert_equal(offsetof(bridge_timing_stats_t, adc_read2_sample), 0x5Cu);
}

ZTEST(timing_stats, test_per_sample_record_divides_and_skips_empty)
{
	timing_stat_t s = { 0 };
	timing_stats_record_per_sample(&s, 100u, 100u + 3000u, 0u);
	zassert_equal(s.count, 0u, "no samples: nothing recorded");
	timing_stats_record_per_sample(&s, 100u, 100u + 3000u, 32u);
	zassert_equal(s.count, 1u);
	zassert_equal(s.last, 93u, "3000 / 32, truncated");
	/* Wrap-safe across the 32-bit counter. */
	timing_stats_record_per_sample(&s, 0xFFFFFF00u, 0x00000100u, 4u);
	zassert_equal(s.last, 128u);
	zassert_equal(s.min, 93u);
	zassert_equal(s.max, 128u);
}

ZTEST_SUITE(timing_stats, NULL, NULL, NULL, NULL, NULL);
