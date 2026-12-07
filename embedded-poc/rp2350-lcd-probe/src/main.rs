//! First light for an ILI9341 SPI LCD (240 x 320) on a Pico 2 W, **with DMA**: `mipidsi` for the init, then a 16-row band drawn into RAM and sent by DMA.
//!
//! Mode: design. **Built, never run** (no board, no panel at hand, 2026-12-07). The screen is the only output: no log, no Wi-Fi, no USB.
//!
//! Why this shape. `mipidsi` 0.10's `Interface` is a blocking trait (`send_pixels` returns when the bytes are out), so a DMA behind it would still hold the
//! CPU for the whole transfer. embassy-rp's `Spi<Async>` implements both the blocking `SpiBus` and an async `write` that runs on DMA; so the init goes
//! through `mipidsi` on `&mut spi` (blocking), the display is dropped (the borrows end, the SPI is ours again), and from then on the pixels are drawn into a
//! band in RAM (`embedded-graphics`' `Framebuffer`, a `DrawTarget`: the shared UI's `render` functions take one) and sent with `spi.write(band).await`:
//! the executor runs other tasks while the DMA moves 7.7 KB. Only the three window commands (ILI9341 `CASET` 2A, `PASET` 2B, `RAMWR` 2C) are written by hand.
//!
//! One band buffer, not two: a second 7.7 KB is more than the Pico 2 W's heap has to spare (`docs/notes/PICO_WEB_UI_MEMORY.md`), so the CPU does not
//! render the next band during a transfer; what it gains is the *other* tasks' time. The numbers a first run should show (render and DMA time of a frame)
//! are drawn on the screen itself: they are what decides whether one buffer is enough.
//!
//! Wiring (SPI0, TX only; a choice made here, not a standard): SCK GP18, MOSI GP19, CS GP17, DC GP20, RST GP21, backlight GP22.
//! The radio of a Pico 2 W is on GP23/24/25/29 and, in `rp2350-wifi`, DMA_CH0; this probe takes DMA_CH1 so the two can be bound together on DMA_IRQ_0.

#![no_std]
#![no_main]

use core::fmt::Write as _;

use embassy_executor::Spawner;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::peripherals::{DMA_CH1, SPI0};
use embassy_rp::spi::{self, Async, Spi};
use embassy_rp::{bind_interrupts, dma};
use embassy_time::{Delay, Instant};
use embedded_graphics::framebuffer::{self, Framebuffer};
use embedded_graphics::mono_font::MonoTextStyle;
use embedded_graphics::mono_font::ascii::FONT_6X10;
use embedded_graphics::pixelcolor::Rgb565;
use embedded_graphics::pixelcolor::raw::{BigEndian, RawU16};
use embedded_graphics::prelude::*;
use embedded_graphics::primitives::{PrimitiveStyle, PrimitiveStyleBuilder, Rectangle};
use embedded_graphics::text::Text;
use embedded_hal_bus::spi::ExclusiveDevice;
use mipidsi::Builder;
use mipidsi::interface::SpiInterface;
use mipidsi::models::ILI9341Rgb565;
use mipidsi::options::{Orientation, Rotation};
use panic_halt as _;

bind_interrupts!(struct Irqs {
    DMA_IRQ_0 => dma::InterruptHandler<DMA_CH1>;
});

const W: usize = 240;
const H: usize = 320;
const BAND_H: usize = 16;
const BAND_BYTES: usize = W * BAND_H * 2;
type Band = Framebuffer<Rgb565, RawU16, BigEndian, W, BAND_H, BAND_BYTES>;

/// 20 MHz: conservative for jumper wires (the panel takes more; not tried). A whole frame at this rate is 153 600 B x 8 / 20 MHz = 61 ms on the wire.
const SPI_HZ: u32 = 20_000_000;

/// One command: DC low for the opcode, high for its arguments (chip select is held by the caller).
fn command(spi: &mut Spi<'_, SPI0, Async>, dc: &mut Output<'_>, op: u8, args: &[u8]) {
    dc.set_low();
    spi.blocking_write(&[op]).unwrap();
    dc.set_high();
    if !args.is_empty() {
        spi.blocking_write(args).unwrap();
    }
}

/// Rows `y .. y + BAND_H` of the panel from `band` (big-endian RGB565): the window commands by hand, the pixels by DMA.
async fn flush(spi: &mut Spi<'_, SPI0, Async>, cs: &mut Output<'_>, dc: &mut Output<'_>, y: usize, band: &[u8]) {
    let (x1, y1) = ((W - 1) as u16, (y + BAND_H - 1) as u16);
    let y0 = y as u16;
    cs.set_low();
    command(spi, dc, 0x2A, &[0, 0, (x1 >> 8) as u8, x1 as u8]);
    command(spi, dc, 0x2B, &[(y0 >> 8) as u8, y0 as u8, (y1 >> 8) as u8, y1 as u8]);
    command(spi, dc, 0x2C, &[]);
    dc.set_high();
    spi.write(band).await.unwrap();
    cs.set_high();
}

/// The picture, for any `DrawTarget`: eight colour bars (a wrong colour order or byte order shows at once), a one-pixel frame on the panel's last row and
/// column (a wrong size or offset cuts it or leaves a gap), FT8 decode lines as the shared UI draws them (14 + 22 = 36 columns of 6 px = 216 px),
/// and the previous frame's render and DMA times.
fn scene<D: DrawTarget<Color = Rgb565>>(d: &mut D, render_ms: u32, dma_ms: u32) {
    let bars = [
        Rgb565::WHITE,
        Rgb565::YELLOW,
        Rgb565::CYAN,
        Rgb565::GREEN,
        Rgb565::MAGENTA,
        Rgb565::RED,
        Rgb565::BLUE,
        Rgb565::BLACK,
    ];
    let bw = (W / 8) as i32;
    for (i, c) in bars.iter().enumerate() {
        let _ = Rectangle::new(Point::new(i as i32 * bw, 0), Size::new(bw as u32, 24))
            .into_styled(PrimitiveStyle::with_fill(*c))
            .draw(d);
    }
    let _ = Rectangle::new(Point::zero(), Size::new(W as u32, H as u32))
        .into_styled(PrimitiveStyleBuilder::new().stroke_color(Rgb565::RED).stroke_width(1).build())
        .draw(d);

    let style = MonoTextStyle::new(&FONT_6X10, Rgb565::WHITE);
    let lines = [
        "ILI9341 240x320, band + DMA",
        " -12  +0.3 1500 CQ JL1NIE PM95",
        "  -5  -0.1  812 JA1XYZ JL1NIE R-08",
        "  +3  +0.1 2210 CQ DX K1ABC FN42",
    ];
    for (i, l) in lines.iter().enumerate() {
        let _ = Text::new(l, Point::new(4, 40 + 12 * i as i32), style).draw(d);
    }
    let mut t = Line::new();
    let _ = write!(t, "last frame: render {} ms, DMA {} ms", render_ms, dma_ms);
    let _ = Text::new(t.as_str(), Point::new(4, 100), style).draw(d);
}

#[embassy_executor::main(executor = "embassy_rp::executor::Executor", entry = "cortex_m_rt::entry")]
async fn main(_spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    let mut cfg = spi::Config::default();
    cfg.frequency = SPI_HZ;
    let mut spi = Spi::new_txonly(p.SPI0, p.PIN_18, p.PIN_19, p.DMA_CH1, Irqs, cfg);
    let mut cs = Output::new(p.PIN_17, Level::High);
    let mut dc = Output::new(p.PIN_20, Level::Low);
    let rst = Output::new(p.PIN_21, Level::Low);
    let _backlight = Output::new(p.PIN_22, Level::High);

    // init through mipidsi on borrows; when `lcd` is dropped the SPI, CS and DC are ours again
    {
        let mut buf = [0u8; 64];
        let dev = ExclusiveDevice::new_no_delay(&mut spi, &mut cs).unwrap();
        let di = SpiInterface::new(dev, &mut dc, &mut buf);
        let _lcd = Builder::new(ILI9341Rgb565, di)
            .display_size(W as u16, H as u16)
            .reset_pin(rst)
            .orientation(Orientation::new().rotate(Rotation::Deg0))
            .init(&mut Delay)
            .unwrap();
    }

    let mut band = Band::new();
    let (mut render_ms, mut dma_ms) = (0u32, 0u32);
    loop {
        let (mut render, mut dma_t) = (0u64, 0u64);
        for y in (0..H).step_by(BAND_H) {
            let t0 = Instant::now();
            band.clear(Rgb565::BLACK).ok();
            scene(&mut band.translated(Point::new(0, -(y as i32))), render_ms, dma_ms);
            let t1 = Instant::now();
            flush(&mut spi, &mut cs, &mut dc, y, band.data()).await;
            let t2 = Instant::now();
            render += (t1 - t0).as_micros();
            dma_t += (t2 - t1).as_micros();
        }
        (render_ms, dma_ms) = ((render / 1000) as u32, (dma_t / 1000) as u32);
        // the frame is on the screen with the previous numbers; the next pass shows these. (A real UI redraws only what changed.)
        embassy_time::Timer::after_millis(500).await;
    }
}

/// A 48-byte `fmt::Write` sink for one line.
struct Line {
    b: [u8; 48],
    n: usize,
}
impl Line {
    const fn new() -> Self {
        Line { b: [0; 48], n: 0 }
    }
    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.b[..self.n]).unwrap_or("")
    }
}
impl core::fmt::Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let t = s.as_bytes();
        let m = t.len().min(self.b.len() - self.n);
        self.b[self.n..self.n + m].copy_from_slice(&t[..m]);
        self.n += m;
        Ok(())
    }
}
