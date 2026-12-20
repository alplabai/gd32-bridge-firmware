### Changed

- **Hard-float build (#353).** The firmware, the bootloader and the GD32 vendor
  library now build with `-mcpu=cortex-m33 -mthumb -mfpu=fpv5-sp-d16
  -mfloat-abi=hard`, so float code runs on the Cortex-M33 FPU instead of libgcc
  soft-float calls (application image text about 2.1 KB smaller).
- The IRC8M `SystemInit()` patch adds `DSB`/`ISB` after the stock CPACR
  CP10/CP11 enable, `system_gd32g5x3.c` is built with `-mgeneral-regs-only` so
  nothing before that enable can use an FP register, and the bootloader clears
  `CONTROL` (so `CONTROL.FPCA`) before jumping to an application slot. CI
  checks the linked images with `tools/check_fpu_enable.py`.
- The application MSP stack is 3K (was 2K): extended FP exception frames take
  the worst measured nesting chain from 1596 B to 1756 B. The bootloader keeps
  2K.
- Not yet measured on silicon: the bench run still has to confirm boot, OTA
  slot hand-off and the float paths (ADC conditioning, TMU, QENC).
