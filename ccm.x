/* C linker-script equivalent: place uninitialized CCM storage separately,
   after cortex-m-rt has defined its SRAM .data/.bss/stack boundaries. */
SECTIONS
{
  .ccmram (NOLOAD) : ALIGN(4)
  {
    *(.ccmram .ccmram.*);
    . = ALIGN(4);
  } > CCM

  /* DMA-facing UVC transport buffers use the independent 16 KiB SRAM2 bank.
     This section is NOLOAD; the UVC initializer clears it before first use. */
  .sram2 (NOLOAD) : ALIGN(8)
  {
    __sram2_start = .;
    *(.sram2 .sram2.*);
    . = ALIGN(8);
    __sram2_end = .;
  } > SRAM2
}
