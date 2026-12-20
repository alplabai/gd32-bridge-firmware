/*
 * Copyright 2026 Alp Lab AB
 * SPDX-License-Identifier: Apache-2.0
 *
 * hal/gd32/fac_inline.h -- the pump's inline FAC accessors -- compiled
 * unchanged against host stand-ins for FAC_STAT / FAC_WDATA_INT /
 * FAC_RDATA_INT (fac_inline/regs/gd32g5x3.h).  Each helper must match the
 * vendor function it replaces (gd32g5x3_fac.c, V1.5.0):
 *
 *   fac_flag_get(flag)        FAC_STAT & flag ? SET : RESET
 *   fac_fixed_data_write(x)   FAC_WDATA_INT = (int16_t)x
 *   fac_fixed_data_read()     (int16_t)FAC_RDATA_INT
 *
 * The adc_seq suite cannot see these bodies: its mock routes the helpers
 * through the vendor-named functions so it can model the Y buffer.
 */

#include <stddef.h>
#include <stdint.h>

#include <zephyr/ztest.h>

#include "fac_inline.h"

volatile uint32_t test_fac_stat;
volatile int16_t  test_fac_wdata;
volatile int16_t  test_fac_rdata;

ZTEST_SUITE(gd32_fac_inline, NULL, NULL, NULL, NULL, NULL);

ZTEST(gd32_fac_inline, test_flag_get_tests_only_the_asked_bits)
{
	static const uint32_t flags[] = {
		FAC_FLAG_YBEF, FAC_FLAG_X0BFF, FAC_FLAG_STEF, FAC_FLAG_GSTEF
	};
	for (size_t i = 0u; i < sizeof flags / sizeof flags[0]; ++i) {
		test_fac_stat = flags[i];
		for (size_t j = 0u; j < sizeof flags / sizeof flags[0]; ++j) {
			zassert_equal((int)fac_flag_get_inline(flags[j]),
			              (int)(i == j ? SET : RESET),
			              "STAT=%#x flag=%#x",
			              (unsigned)flags[i],
			              (unsigned)flags[j]);
		}
	}
	test_fac_stat = 0xFFFFFFFFu & ~FAC_FLAG_X0BFF;
	zassert_equal((int)fac_flag_get_inline(FAC_FLAG_X0BFF), (int)RESET, "every other bit set");
	test_fac_stat = 0u;
	zassert_equal((int)fac_flag_get_inline(FAC_FLAG_STEF | FAC_FLAG_GSTEF), (int)RESET);
	test_fac_stat = FAC_FLAG_GSTEF;
	zassert_equal(
	    (int)fac_flag_get_inline(FAC_FLAG_STEF | FAC_FLAG_GSTEF), (int)SET, "any bit of the mask");
	test_fac_stat = 0u;
}

ZTEST(gd32_fac_inline, test_data_write_stores_the_signed_16_bit_word)
{
	static const int16_t xs[] = { 0, 1, -1, 4096, -8192, INT16_MAX, INT16_MIN };
	for (size_t i = 0u; i < sizeof xs / sizeof xs[0]; ++i) {
		fac_fixed_data_write_inline(xs[i]);
		zassert_equal(test_fac_wdata, xs[i]);
	}
	zassert_equal(sizeof test_fac_wdata, 2u, "a halfword store, as REG16_INT");
	test_fac_wdata = 0;
}

ZTEST(gd32_fac_inline, test_data_read_returns_the_signed_16_bit_word)
{
	static const int16_t ys[] = { 0, 1, -1, -8192, INT16_MAX, INT16_MIN };
	for (size_t i = 0u; i < sizeof ys / sizeof ys[0]; ++i) {
		test_fac_rdata        = ys[i];
		const int32_t widened = (int32_t)fac_fixed_data_read_inline();
		zassert_equal(widened, (int32_t)ys[i], "sign-extended like the vendor read");
	}
	test_fac_rdata = 0;
}
