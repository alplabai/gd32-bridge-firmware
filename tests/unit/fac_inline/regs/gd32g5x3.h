/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Host stand-in for the three FAC registers hal/gd32/fac_inline.h touches.
 *
 * The vendor macros (gd32g5x3.h / gd32g5x3_fac.h, V1.5.0) are
 *   REG32(addr)       (*(volatile uint32_t *)(uint32_t)(addr))
 *   REG16_INT(addr)   (*(volatile int16_t *)(uint32_t)(addr))
 *   FAC_STAT          REG32(FAC + 0x14)
 *   FAC_WDATA_INT     REG16_INT(FAC + 0x18)
 *   FAC_RDATA_INT     REG16_INT(FAC + 0x1C)
 *   FAC_FLAG_YBEF     BIT(0)    FAC_FLAG_X0BFF  BIT(1)
 *   FAC_FLAG_STEF     BIT(10)   FAC_FLAG_GSTEF  BIT(11)
 * so this header keeps the same types and access widths over plain host
 * variables, and the real fac_inline.h compiles against it unchanged.
 */
#ifndef GD32_BRIDGE_TEST_FAC_INLINE_REGS_H
#define GD32_BRIDGE_TEST_FAC_INLINE_REGS_H

#include <stdint.h>

typedef enum { RESET = 0, SET = !RESET } FlagStatus;

extern volatile uint32_t test_fac_stat;
extern volatile int16_t  test_fac_wdata;
extern volatile int16_t  test_fac_rdata;

#define FAC_STAT      test_fac_stat
#define FAC_WDATA_INT test_fac_wdata
#define FAC_RDATA_INT test_fac_rdata

#define FAC_FLAG_YBEF  ((uint32_t)1u << 0)
#define FAC_FLAG_X0BFF ((uint32_t)1u << 1)
#define FAC_FLAG_STEF  ((uint32_t)1u << 10)
#define FAC_FLAG_GSTEF ((uint32_t)1u << 11)

#endif /* GD32_BRIDGE_TEST_FAC_INLINE_REGS_H */
