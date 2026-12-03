/* Custom memory sections: CCM storage and DMA-accessible SRAM2 buffers.
   These sections are separate from the standard cortex-m-rt sections. */
SECTIONS
{
  .ccmram (NOLOAD) : ALIGN(4)
  {
    *(.ccmram .ccmram.*);
    . = ALIGN(4);
  } > CCM
}
