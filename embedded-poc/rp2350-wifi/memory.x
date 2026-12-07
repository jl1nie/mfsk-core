/* Pico 2 W: 4 MB flash (XIP at 0x10000000), 512 KB of striped SRAM, and SRAM8 and SRAM9 (the two 4 KB banks, direct mapped, after it): `.sram8` holds the web UI's buffers
   (`src/web.rs`); SRAM9 is left whole (the LCD's band, `rp2350-lcd-probe`). embassy-rp's start block after the vector table. */
MEMORY
{
  FLASH : ORIGIN = 0x10000000, LENGTH = 4096K
  RAM   : ORIGIN = 0x20000000, LENGTH = 512K
  SRAM8 : ORIGIN = 0x20080000, LENGTH = 4K
  SRAM9 : ORIGIN = 0x20081000, LENGTH = 4K
}

SECTIONS {
    .start_block : ALIGN(4)
    {
        __start_block_addr = .;
        KEEP(*(.start_block));
        KEEP(*(.boot_info));
    } > FLASH
} INSERT AFTER .vector_table;

_stext = ALIGN(ADDR(.start_block) + SIZEOF(.start_block), 8);

SECTIONS {
    .bi_entries : ALIGN(4)
    {
        __bi_entries_start = .;
        KEEP(*(.bi_entries));
        . = ALIGN(4);
        __bi_entries_end = .;
    } > FLASH
} INSERT AFTER .text;

SECTIONS {
    .end_block : ALIGN(4)
    {
        __end_block_addr = .;
        KEEP(*(.end_block));
    } > FLASH
} INSERT AFTER .uninit;

PROVIDE(start_to_end = __end_block_addr - __start_block_addr);
PROVIDE(end_to_start = __start_block_addr - __end_block_addr);

/* the web UI's buffers (`src/web.rs`): uninitialised, taken and zeroed once by the HTTP task */
SECTIONS {
    .sram8 (NOLOAD) : ALIGN(4)
    {
        *(.sram8 .sram8.*);
    } > SRAM8
} INSERT AFTER .uninit;
