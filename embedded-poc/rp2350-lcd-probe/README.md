# rp2350-lcd-probe: first light for an ILI9341 SPI LCD on a Pico 2 W, with DMA

**Built, never run** (2026-12-07; no Pico and no panel at hand). The screen is the only output (no Wi-Fi, no USB, no log). Each frame: eight colour bars, a one-pixel frame at the
panel's edge, three FT8 decode lines (14 + 22 = 36 columns of 6 px, the shared UI's row), and **the previous frame's render and DMA time in ms**: what a first run should read off the screen.

```sh
cargo build --release          # UF2: ../rp2350-wifi/elf2uf2.py on the ELF, then BOOTSEL and copy
```

## Shape (why it is not just `mipidsi`)

`mipidsi` 0.10's `Interface` is blocking: `send_pixels` returns when the bytes are out, so a DMA behind it would still hold the CPU for the whole transfer.
embassy-rp's `Spi<Async>` implements both the blocking `SpiBus` and an async `write` on DMA, so:

1. **init** through `mipidsi` on `&mut spi` (blocking; `ILI9341Rgb565`, 240 x 320), then the display is dropped and the SPI, CS and DC are ours again;
2. **draw** a 16-row band into RAM (`embedded-graphics`' `Framebuffer`, 240 x 16 x 2 = 7 680 B; a `DrawTarget`, so the shared UI's `render` functions would take it; a pixel outside the band is a no-op, read in
   the crate's source) through `translated(0, -y)`: the whole scene is run once per band and the band keeps its rows;
3. **send** it with `spi.write(band).await` (DMA; the executor runs other tasks meanwhile). The three window commands (`CASET` 2A, `PASET` 2B, `RAMWR` 2C) are written by hand.

One band buffer, not two: a second 7.7 KB does not fit what the Pico 2 W's heap has to spare (`docs/notes/PICO_WEB_UI_MEMORY.md`), so the CPU does not render the next band during a transfer;
it gains the *other* tasks' time. Whether that is enough is what the on-screen numbers are for.

Wiring (SPI0, TX only; a choice made here, not a standard): SCK GP18, MOSI GP19, CS GP17, DC GP20, RST GP21, backlight GP22. 3.3 V logic; the Pico 2 W's radio uses GP23/24/25/29 and, in `rp2350-wifi`,
DMA_CH0: this probe takes DMA_CH1, which would be bound beside it on DMA_IRQ_0. SPI at 20 MHz (a whole frame is 61 ms on the wire; the panel takes more, not tried).
Measured (build only): `.text` 13.5 KB, `.bss` 8.2 KB (the band 7.7 KB of it), no heap.

If nothing shows: the module's pinout and 3.3 V, the backlight pin, the reset pin, `SPI_HZ`, `Rotation`. Wrong colours: `ColorOrder` (the bars show it). Many ILI9341 modules are 3.3 V only.
Not checked: that the DMA transfer and the blocking window commands do not race (each `write` is awaited and the busy flag is polled before CS goes high), the bus contention of DMA with core 1's search, the ILI9341's
SPI limit in its datasheet.
