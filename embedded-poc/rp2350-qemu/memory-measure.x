/* The MEASUREMENT build: the whole 2 MB of QEMU's data SRAM, so a run that would not fit a Pico 2 still finishes and its PEAK heap can be read.
   `run.sh measure` copies this over memory.x for the build and restores it. */
MEMORY
{
  FLASH : ORIGIN = 0x10000000, LENGTH = 2048K
  RAM   : ORIGIN = 0x28000000, LENGTH = 2048K
}
