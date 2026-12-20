/*
 * Copyright 2026 Alp Lab AB
 * SPDX-License-Identifier: Apache-2.0
 *
 * Inline FAC data-plane accessors for the per-sample DSP pump
 * (adc_dsp_pump_stream in adc_stream.c).
 *
 * The vendor library's fac_flag_get(), fac_fixed_data_write() and
 * fac_fixed_data_read() (gd32g5x3_fac.c) are out-of-line functions, so the
 * pump paid five or more `bl` calls per sample for what are single register
 * accesses.  These helpers are the same accesses, written against the
 * vendor's own register macros from gd32g5x3_fac.h:
 *
 *   fac_flag_get_inline(flag)       FAC_STAT & flag, as SET / RESET
 *   fac_fixed_data_write_inline(x)  16-bit store to FAC_WDATA_INT
 *   fac_fixed_data_read_inline()    16-bit signed load from FAC_RDATA_INT
 *
 * Same register, same access width, same order at every call site as the
 * vendor function each one replaces.  The configuration path keeps using the
 * vendor functions; only the per-sample loop uses these.
 *
 * Host tests: the adc_seq register mock (tests/unit/adc_seq/mock/gd32g5x3.h)
 * models FAC behaviour through the vendor-named functions, so it defines
 * GD32_BRIDGE_HAL_GD32_FAC_INLINE_H itself and supplies versions of these
 * three helpers that call those functions.  Including this header after the
 * mock is then a no-op.
 */

#ifndef GD32_BRIDGE_HAL_GD32_FAC_INLINE_H
#define GD32_BRIDGE_HAL_GD32_FAC_INLINE_H

#include <stdint.h>

#include "gd32g5x3.h"

/* fac_flag_get() body: SET when any bit of `flag` is set in FAC_STAT. */
__attribute__((always_inline)) static inline FlagStatus fac_flag_get_inline(uint32_t flag)
{
	return ((FAC_STAT & flag) != 0u) ? SET : RESET;
}

/* fac_fixed_data_write() body: one 16-bit store of a q1.15 input to X0. */
__attribute__((always_inline)) static inline void fac_fixed_data_write_inline(int16_t data)
{
	FAC_WDATA_INT = data;
}

/* fac_fixed_data_read() body: one 16-bit signed load of a q1.15 output from Y. */
__attribute__((always_inline)) static inline int16_t fac_fixed_data_read_inline(void)
{
	return (int16_t)FAC_RDATA_INT;
}

#endif /* GD32_BRIDGE_HAL_GD32_FAC_INLINE_H */
