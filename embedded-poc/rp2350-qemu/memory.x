/* The FIT build: what a Pico 2 has. QEMU's mps2-an505 has 2 MB of code SRAM at 0x10000000 and 2 MB of data SRAM at 0x28000000 (its 0x20000000 SRAM is only
   32 KB), so the ADDRESSES are QEMU's; the SIZES are the Pico 2's: RAM 512 KB (the RP2350's 520 KB minus a margin for the boot ROM's use), code in the 2 MB
   QEMU has (a Pico 2 has 4 MB: the image is about 0.5 MB). The link fails if either is exceeded, and the heap arena (main.rs, RP2350_HEAP_KB) is inside the 512 KB. */
MEMORY
{
  FLASH : ORIGIN = 0x10000000, LENGTH = 2048K
  RAM   : ORIGIN = 0x28000000, LENGTH = 512K
}
