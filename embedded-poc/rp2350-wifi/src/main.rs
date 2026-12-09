// SPDX-License-Identifier: GPL-3.0-only
//! Prototype, stage 1: a Pico 2 W joins Wi-Fi (CYW43439 over PIO SPI, embassy), connects to a SpyServer, asks for IQ around the FT8 dial (int16, the lowest
//! rate of 12 kS/s or more), and reports once a second what arrives: bytes, messages, sequence gaps, the longest gap between messages. No decode yet.
//!
//! Build settings (environment, read at build time and never written to a file): `WIFI_SSID`, `WIFI_PASS`, `SPY_ADDR` (`a.b.c.d:port`), `DIAL_HZ` (default
//! 7 074 000). The report goes to USB CDC (any byte from the host sends what is buffered).
// the bench build stops in `bench_run` before the Wi-Fi start-up
#![cfg_attr(bench, allow(unreachable_code))]
#![no_std]
#![no_main]

extern crate alloc;
mod config;
mod ft4;
mod ft8;
mod icom;
mod qso;
mod rx;
mod tx;
mod web;
// the QSO machines and their arithmetic, from the boards' shared crate (pure: `heapless` and `alloc`; tested on the host by `hosttest/mfsk-app-shared`)
#[path = "../../mfsk-app-shared/src/activator.rs"]
#[allow(dead_code)]
mod activator;
#[path = "../../mfsk-app-shared/src/gps_edge.rs"]
#[allow(dead_code)]
mod gps_edge;
#[path = "../../mfsk-app-shared/src/adif.rs"]
#[allow(dead_code)]
mod adif;
#[path = "../../mfsk-app-shared/src/civil_time.rs"]
#[allow(dead_code)]
mod civil_time;
#[path = "../../mfsk-app-shared/src/hunter.rs"]
#[allow(dead_code)]
mod hunter;
#[path = "../../mfsk-app-shared/src/tx_plan.rs"]
#[allow(dead_code)]
mod tx_plan;
// the QSO machines of one station as one value (the logic `qso.rs` used to hold): pure, host-tested, and run by the Zero 2 W's `apps/portable` too
#[path = "../../mfsk-app-shared/src/session.rs"]
#[allow(dead_code)]
mod session;
// the web UI's parser, ring and JSON: pure `core`, tested on the host (`hosttest/mfsk-app-shared/tests/web_ui.rs`) and measured under QEMU (`rp2350-qemu`)
#[path = "../../mfsk-app-shared/src/web_ui.rs"]
#[allow(dead_code)]
mod web_ui;

use core::fmt::Write as _;

use cyw43::JoinOptions;
use cyw43_pio::{PioSpi, RM2_CLOCK_DIVIDER};
use embassy_executor::Spawner;
use embassy_net::tcp::TcpSocket;
use embassy_net::{Ipv4Address, IpEndpoint, StackResources};
use embassy_rp::gpio::{Level, Output};
use embassy_rp::peripherals::{DMA_CH0, PIO0, USB};
use embassy_rp::pio::{InterruptHandler as PioIrq, Pio};
use embassy_rp::usb::{Driver, InterruptHandler as UsbIrq};
use embassy_rp::{bind_interrupts, dma};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pipe::Pipe;
use embassy_time::{Duration, Instant, Timer};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver, Sender, State as CdcState};
use static_cell::StaticCell;

bind_interrupts!(struct Irqs {
    PIO0_IRQ_0 => PioIrq<PIO0>;
    DMA_IRQ_0 => dma::InterruptHandler<DMA_CH0>;
    USBCTRL_IRQ => UsbIrq<USB>;
});

#[unsafe(link_section = ".bi_entries")]
#[used]
pub static PICOTOOL_ENTRIES: [embassy_rp::binary_info::EntryAddr; 2] = [
    embassy_rp::binary_info::rp_program_name!(c"rp2350-wifi"),
    embassy_rp::binary_info::rp_program_description!(c"SpyServer IQ over Wi-Fi, FT8 prototype"),
];

// ---- the log: a pipe the USB task drains --------------------------------------------------------------------------------

/// `try_write` until all is in: the pipe is a ring, and one write stops at its end (a line that straddled it lost its tail: 85 audio lines in 75 s).
fn pipe_write_all(mut b: &[u8]) {
    while !b.is_empty() {
        match LOG.try_write(b) {
            Ok(k) if k > 0 => b = &b[k..],
            _ => break,
        }
    }
}

/// 16 KB: with `DUMP` the slot's audio goes out here too (base64, about 21 KB/s), and a USB stall of 0.7 s must not drop it.
pub static LOG: Pipe<CriticalSectionRawMutex, 16384> = Pipe::new();
/// Report lines core 0 dropped because the pipe was full.
pub static LOG_DROPPED: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);
/// Audio lines dropped because the pipe was full (`DUMP`).
pub static DUMP_DROPPED: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);

/// `DUMP=1` (build): a block of a slot's audio as one line, `A <slot UTC s> <offset in the slot> <base64 of the i16 samples, little endian>`, written whole or not at
/// all (the line is made first; if the pipe has not the room, it is dropped and counted: a slot with a gap is left out of the comparison).
pub fn dump_audio(slot_s: i64, offset: usize, samples: &[i16]) {
    if !config::DUMP.load(core::sync::atomic::Ordering::Relaxed) {
        return;
    }
    const T: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut line = [0u8; 48 + 4 * (2 * 512 / 3 + 1)];
    let mut n = 0;
    let mut put = |b: &[u8], n: &mut usize| {
        line[*n..*n + b.len()].copy_from_slice(b);
        *n += b.len();
    };
    let mut head = heapless_line::Line::new();
    let _ = write!(head, "A {} {} ", slot_s, offset);
    put(head.as_bytes(), &mut n);
    for chunk in samples.chunks(512) {
        let bytes: alloc::vec::Vec<u8> = chunk.iter().flat_map(|v| v.to_le_bytes()).collect();
        for g in bytes.chunks(3) {
            let b = [g[0], *g.get(1).unwrap_or(&0), *g.get(2).unwrap_or(&0)];
            let v = (b[0] as u32) << 16 | (b[1] as u32) << 8 | b[2] as u32;
            let enc = [
                T[(v >> 18) as usize & 63],
                T[(v >> 12) as usize & 63],
                if g.len() > 1 { T[(v >> 6) as usize & 63] } else { b'=' },
                if g.len() > 2 { T[v as usize & 63] } else { b'=' },
            ];
            put(&enc, &mut n);
        }
        break; // one block a line: callers pass at most 512 samples
    }
    put(b"\r\n", &mut n);
    if LOG.free_capacity() >= n {
        pipe_write_all(&line[..n]);
    } else {
        DUMP_DROPPED.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    }
}

/// One line into the log (dropped if the pipe is full: the report must never block the radio).
pub fn log_line(args: core::fmt::Arguments) {
    let mut s: heapless_line::Line = heapless_line::Line::new();
    let _ = s.write_fmt(args);
    s.end();
    // core 1 (SIO CPUID 1) waits for room: the USB task runs on core 0 and drains the pipe meanwhile. Core 0 must not wait (it would stop that task): its line
    // is dropped and counted. With `DUMP` the audio fills the pipe, and the decodes core 1 printed in a burst were dropped (276 of 523 lines arrived).
    let on_core1 = unsafe { core::ptr::read_volatile(0xd000_0000 as *const u32) } == 1;
    if on_core1 {
        // at most about 50 ms (a USB stall the host recovers from); with no host reading (on battery, the port closed) the line is dropped and counted, or core 1
        // would stop decoding for good (a reviewer, 2026-12-06)
        let t0 = embassy_time::Instant::now();
        while LOG.free_capacity() < s.as_bytes().len() {
            if t0.elapsed().as_millis() > 50 {
                LOG_DROPPED.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
                return;
            }
            cortex_m::asm::nop();
        }
        pipe_write_all(s.as_bytes());
    } else if LOG.free_capacity() >= s.as_bytes().len() {
        pipe_write_all(s.as_bytes());
    } else {
        LOG_DROPPED.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    }
}
#[macro_export]
macro_rules! info {
    ($($t:tt)*) => { $crate::log_line(format_args!($($t)*)) };
}

mod heapless_line {
    /// A fixed 400-byte line buffer (logging allocates nothing). Text past its end is cut, and the caller's line end still goes in (`end`): a cut line that
    /// lost its end ran into the next one (the `DUMP` audio line after a long report, 77 samples a slot lost to the parser).
    pub struct Line {
        buf: [u8; 400],
        len: usize,
    }
    impl Line {
        pub fn new() -> Self {
            Self { buf: [0; 400], len: 0 }
        }
        pub fn end(&mut self) {
            let at = self.len.min(self.buf.len() - 2);
            self.buf[at..at + 2].copy_from_slice(b"\r\n");
            self.len = at + 2;
        }
        pub fn as_bytes(&self) -> &[u8] {
            &self.buf[..self.len]
        }
    }
    impl core::fmt::Write for Line {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            let n = s.len().min(self.buf.len() - self.len);
            self.buf[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
            self.len += n;
            Ok(())
        }
    }
}

#[embassy_executor::task]
async fn usb_task(mut usb: embassy_usb::UsbDevice<'static, Driver<'static, USB>>) -> ! {
    usb.run().await
}

#[embassy_executor::task]
async fn log_task(mut tx: Sender<'static, Driver<'static, USB>>) -> ! {
    let mut buf = [0u8; 64];
    loop {
        tx.wait_connection().await;
        loop {
            let n = LOG.read(&mut buf).await;
            if tx.write_packet(&buf[..n]).await.is_err() {
                break;
            }
        }
    }
}

/// The host's commands: a packet that is exactly `B` sends the board back to the boot ROM's drive for the next UF2 (no button; `flash.sh`); anything else is lines of
/// settings (`config::apply`: `dial`, `spy`, `qso`, `parity`, `blind`, `dump`, `show`), each answered with the `config:` line or `config error: ...`. Only a one-byte `B`
/// reboots, since a callsign in a `qso` line may hold one.
/// Which side took a command line.
pub enum CmdKind {
    Qso,
    Config,
}

/// One command line, from the USB port (`cmd_task`) or the web (`web.rs`): the QSO machines' commands first (`me`, `cq`, `call`, `stop`, `arm`, `disarm`, `txdf`, `sim`,
/// `status`), then the settings (`config::apply`). **The caller decides who may send a keying command**: the web asks for the radio's account first.
pub fn run_command(text: &str) -> (CmdKind, Result<(), &'static str>) {
    match qso::command(text) {
        Some(r) => (CmdKind::Qso, r),
        None => (CmdKind::Config, config::apply(text)),
    }
}

#[embassy_executor::task]
async fn cmd_task(mut rx: Receiver<'static, Driver<'static, USB>>) -> ! {
    let mut buf = [0u8; 64];
    let mut line = [0u8; 96];
    let mut n_line = 0usize;
    loop {
        rx.wait_connection().await;
        while let Ok(n) = rx.read_packet(&mut buf).await {
            if n == 1 && buf[0] == b'B' {
                embassy_rp::rom_data::reset_to_usb_boot(0, 0);
            }
            for &b in &buf[..n] {
                if b == b'\n' || b == b'\r' {
                    if n_line > 0 {
                        match core::str::from_utf8(&line[..n_line]) {
                            Err(_) => info!("config error: not text"),
                            Ok(text) => match run_command(text) {
                                (CmdKind::Qso, Ok(())) => {}
                                (CmdKind::Qso, Err(e)) => info!("qso error: {}", e),
                                (CmdKind::Config, Ok(())) => config::show(),
                                (CmdKind::Config, Err(e)) => info!("config error: {}", e),
                            },
                        }
                    }
                    n_line = 0;
                } else if n_line < line.len() {
                    line[n_line] = b;
                    n_line += 1;
                }
            }
        }
    }
}

// ---- Wi-Fi and the network ------------------------------------------------------------------------------------------------

#[embassy_executor::task]
async fn cyw43_task(runner: cyw43::Runner<'static, cyw43::SpiBus<Output<'static>, PioSpi<'static, PIO0, 0>>>) -> ! {
    runner.run().await
}

#[embassy_executor::task]
async fn net_task(mut runner: embassy_net::Runner<'static, cyw43::NetDriver<'static>>) -> ! {
    runner.run().await
}

// ---- SpyServer (apps/sdr-io/src/spyserver.rs, the same constants) --------------------------------------------------------

const PROTOCOL_VERSION: u32 = (2 << 24) | 1700;
const CMD_HELLO: u32 = 0;
const CMD_SET_SETTING: u32 = 2;
const CMD_PING: u32 = 3;
const SET_STREAMING_MODE: u32 = 0;
const SET_STREAMING_ENABLED: u32 = 1;
const SET_IQ_FORMAT: u32 = 100;
const SET_IQ_FREQUENCY: u32 = 101;
const SET_IQ_DECIMATION: u32 = 102;
const STREAM_MODE_IQ_ONLY: u32 = 1;
const FORMAT_INT16: u32 = 2;
const MSG_DEVICE_INFO: u32 = 0;
const MSG_CLIENT_SYNC: u32 = 1;
const MSG_PONG: u32 = 2;
const MSG_INT16_IQ: u32 = 101;

async fn send_cmd(s: &mut TcpSocket<'_>, cmd: u32, body: &[u8]) -> Result<(), embassy_net::tcp::Error> {
    let mut h = [0u8; 8];
    h[..4].copy_from_slice(&cmd.to_le_bytes());
    h[4..].copy_from_slice(&(body.len() as u32).to_le_bytes());
    write_all(s, &h).await?;
    write_all(s, body).await
}
async fn write_all(s: &mut TcpSocket<'_>, mut b: &[u8]) -> Result<(), embassy_net::tcp::Error> {
    while !b.is_empty() {
        let n = s.write(b).await?;
        b = &b[n..];
    }
    Ok(())
}
async fn set(s: &mut TcpSocket<'_>, setting: u32, value: u32) -> Result<(), embassy_net::tcp::Error> {
    let mut b = [0u8; 8];
    b[..4].copy_from_slice(&setting.to_le_bytes());
    b[4..].copy_from_slice(&value.to_le_bytes());
    send_cmd(s, CMD_SET_SETTING, &b).await
}
async fn read_exact(s: &mut TcpSocket<'_>, mut b: &mut [u8]) -> Result<(), ()> {
    while !b.is_empty() {
        match s.read(b).await {
            Ok(0) | Err(_) => return Err(()),
            Ok(n) => b = &mut b[n..],
        }
    }
    Ok(())
}

/// A message's header (20 bytes): `(kind, seq, body size)`.
async fn read_header(s: &mut TcpSocket<'_>) -> Result<(u32, u32, usize), ()> {
    let mut h = [0u8; 20];
    read_exact(s, &mut h).await?;
    let f = |i: usize| u32::from_le_bytes(h[4 * i..4 * i + 4].try_into().unwrap());
    Ok((f(1) & 0xffff, f(3), f(4) as usize))
}

/// One SNTP exchange: UTC (ns) minus `Instant` (ns), the request's midpoint taken as the server's time, and the round trip (us).
async fn sntp(stack: embassy_net::Stack<'_>, host: &str) -> Option<(i64, u64)> {
    use embassy_net::udp::{PacketMetadata, UdpSocket};
    let ip = match stack.dns_query(host, embassy_net::dns::DnsQueryType::A).await {
        Ok(v) if !v.is_empty() => v[0],
        _ => return None,
    };
    let (mut rm, mut tm) = ([PacketMetadata::EMPTY; 2], [PacketMetadata::EMPTY; 2]);
    let (mut rb, mut tb) = ([0u8; 128], [0u8; 128]);
    let mut sock = UdpSocket::new(stack, &mut rm, &mut rb, &mut tm, &mut tb);
    sock.bind(0).ok()?;
    let mut req = [0u8; 48];
    req[0] = 0x23; // LI 0, version 4, client
    let t1 = Instant::now();
    sock.send_to(&req, (ip, 123)).await.ok()?;
    let mut buf = [0u8; 64];
    let (n, _) = embassy_time::with_timeout(Duration::from_secs(2), sock.recv_from(&mut buf)).await.ok()?.ok()?;
    let t4 = Instant::now();
    if n < 48 {
        return None;
    }
    // the transmit timestamp: seconds since 1900 and a 32-bit fraction
    let secs = u32::from_be_bytes(buf[40..44].try_into().unwrap()) as i64 - 2_208_988_800;
    let frac = u32::from_be_bytes(buf[44..48].try_into().unwrap()) as i64;
    let server_ns = secs * 1_000_000_000 + (frac * 1_000_000_000 >> 32);
    let mid_ns = (t1.as_micros() as i64 + t4.as_micros() as i64) * 500;
    Some((server_ns - mid_ns, (t4 - t1).as_micros()))
}

/// Eight SNTP readings 300 ms apart, the one with the shortest round trip: (UTC minus `Instant`, ns; that round trip, us).
async fn sync_clock(stack: embassy_net::Stack<'_>, host: &str) -> Option<(i64, u64)> {
    let mut best: Option<(i64, u64)> = None;
    for _ in 0..8 {
        if let Some((off, rtt)) = sntp(stack, host).await
            && best.is_none_or(|b| rtt < b.1)
        {
            best = Some((off, rtt));
        }
        Timer::after(Duration::from_millis(300)).await;
    }
    best
}

/// The clock synchronised again every 10 minutes: the board's crystal is not UTC's, and one reading at boot left its error to grow with the run (a crystal 30 ppm off
/// is 0.1 s an hour, a third of the tail's margin). The time moves the slot grid gradually (`IqReceiver::set_time` slews at most 400 ppm). Each re-sync reports how
/// far the offset moved and the crystal's error that makes, so the drift is measured on every run instead of by a run of its own.
#[embassy_executor::task]
async fn ntp_task(stack: embassy_net::Stack<'static>, host: &'static str) -> ! {
    let mut last = (ft8::UTC_OFF_NS.load(core::sync::atomic::Ordering::Relaxed), Instant::now());
    loop {
        Timer::after(Duration::from_secs(600)).await;
        if let Some((off, rtt)) = sync_clock(stack, host).await {
            let now = Instant::now();
            let moved = off - last.0;
            let secs = (now - last.1).as_micros() as f64 / 1e6;
            ft8::UTC_OFF_NS.store(off, core::sync::atomic::Ordering::Relaxed);
            info!(
                "SNTP again: the offset moved {:+.1} ms in {:.0} s ({:+.1} ppm of the board's crystal), round trip {} us",
                moved as f64 / 1e6,
                secs,
                moved as f64 / 1e3 / secs,
                rtt
            );
            last = (off, now);
        }
    }
}

#[embassy_executor::main(executor = "embassy_rp::executor::Executor", entry = "cortex_m_rt::entry")]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());
    // core 0's stack limit (MSPLIM at `_stack_end`, the end of `.uninit`): an overflow faults at the instruction (UsageFault STKOF) instead of writing over the statics
    // below it; core 1 has its own from `spawn_core1`
    let _ = embassy_rp::install_core0_stack_guard();
    // the settings the host may change at run time, from the build's defaults: before anything reads them (core 1, the network)
    config::init();
    config::show();
    ft8::heap_init();
    // the QSO machines' state on the heap (made here)
    qso::boot();
    // core 0's stack painted from the end of .uninit to 1 KB under the current SP, for the report of its deepest use
    unsafe extern "C" {
        static mut __euninit: u32;
    }
    let lo = (core::ptr::addr_of_mut!(__euninit) as usize + 3) & !3;
    let sp = cortex_m::register::msp::read() as usize;
    let mut a = lo;
    while a < sp - 1024 {
        unsafe { core::ptr::write_volatile(a as *mut u32, 0xA5A5_A5A5) };
        a += 4;
    }
    CORE0_STACK_LO.store(lo, core::sync::atomic::Ordering::Relaxed);
    // 32 KB: at 20 KB the tail's OSD ran off its end (painted: 20 472 of 20 480 B used, then core 1 stopped and every later slot was dropped)
    static mut CORE1_STACK: embassy_rp::multicore::Stack<{ 32 * 1024 }> = embassy_rp::multicore::Stack::new();
    // painted, for the report of its deepest use
    unsafe {
        let st = &mut *core::ptr::addr_of_mut!(CORE1_STACK);
        st.mem.fill(0xA5);
        CORE1_STACK_LO.store(st.mem.as_ptr() as usize, core::sync::atomic::Ordering::Relaxed);
        CORE1_STACK_LEN.store(st.mem.len(), core::sync::atomic::Ordering::Relaxed);
    }
    // core 1: the protocol's decode loop (`proto ft8|ft4` at run time, `PROTO` the build's default; `rx.rs`)
    embassy_rp::multicore::spawn_core1(p.CORE1, unsafe { &mut *core::ptr::addr_of_mut!(CORE1_STACK) }, || rx::core1_main());

    // USB CDC for the report
    let driver = Driver::new(p.USB, Irqs);
    let mut config = embassy_usb::Config::new(0x2e8a, 0x000a);
    config.manufacturer = Some("mfsk-core");
    config.product = Some("rp2350-wifi prototype");
    config.serial_number = Some("WIFI");
    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static CDC_STATE: StaticCell<CdcState> = StaticCell::new();
    let mut builder = embassy_usb::Builder::new(
        driver,
        config,
        CONFIG_DESC.init([0; 256]),
        BOS_DESC.init([0; 256]),
        &mut [],
        CONTROL_BUF.init([0; 64]),
    );
    let class = CdcAcmClass::new(&mut builder, CDC_STATE.init(CdcState::new()), 64);
    spawner.spawn(usb_task(builder.build()).unwrap());
    let (tx, rx) = class.split();
    spawner.spawn(log_task(tx).unwrap());
    spawner.spawn(cmd_task(rx).unwrap());
    info!("rp2350-wifi: up");
    if let Some(f) = fault_record() {
        info!(
            "LAST FAULT: core {} pc {:#010x} lr {:#010x} sp {:#010x} xpsr {:#010x} cfsr {:#010x} hfsr {:#010x} mmfar {:#010x} bfar {:#010x} (msplim {:#010x})",
            f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7], f[8], f[9]
        );
    }
    if let Some((kind, extra, a)) = last_stop() {
        if kind == 1 && extra != 0 {
            info!(
                "LAST RUN STOPPED: panic at line {} of a file named {}{}... ({} characters)",
                a,
                ((extra >> 13) & 0x7f) as u8 as char,
                ((extra >> 6) & 0x7f) as u8 as char,
                extra & 63
            );
        } else if kind == 2 {
            // the whole record is `LAST FAULT` above (if the RAM kept it)
            info!("LAST RUN STOPPED: HardFault on core {} at pc {:#x}", extra & 1, a);
        } else {
            info!(
                "LAST RUN STOPPED: kind {} (1 panic: line; 3 out of heap) raw {:#x}: request {} KB, live {} KB, backlog {} KB, phase {} (1 fill, 2 emit, 3 closed slot waiting, 4 tail search, 5 tail decode, 6 tail OSD, 7 core 0's emit share)",
                kind,
                a,
                a & 1023,
                (a >> 10) & 1023,
                (a >> 20) & 255,
                a >> 28
            );
        }
    }

    // the bench never returns; what follows is the Wi-Fi build's
    #[cfg(bench)]
    if option_env!("PROTO") == Some("ft4") {
        bench_run4().await;
    } else {
        bench_run().await;
    }

    // Wi-Fi
    let fw = cyw43::aligned_bytes!("../fw/43439A0.bin");
    let clm = cyw43::aligned_bytes!("../fw/43439A0_clm.bin");
    let nvram = cyw43::aligned_bytes!("../fw/nvram_rp2040.bin");
    let pwr = Output::new(p.PIN_23, Level::Low);
    let cs = Output::new(p.PIN_25, Level::High);
    let mut pio = Pio::new(p.PIO0, Irqs);
    let spi = PioSpi::new(
        &mut pio.common,
        pio.sm0,
        RM2_CLOCK_DIVIDER,
        pio.irq0,
        cs,
        p.PIN_24,
        p.PIN_29,
        dma::Channel::new(p.DMA_CH0, Irqs),
    );
    static STATE: StaticCell<cyw43::State> = StaticCell::new();
    let (net_device, mut control, runner) = cyw43::new(STATE.init(cyw43::State::new()), pwr, spi, fw, nvram).await;
    spawner.spawn(cyw43_task(runner).unwrap());
    control.init(clm).await;
    control.set_power_management(cyw43::PowerManagementMode::None).await;

    // DHCP, DNS, SNTP's socket and the source's: the SpyServer's TCP one, or the radio's three UDP ones (control, CI-V, audio)
    static RESOURCES: StaticCell<StackResources<8>> = StaticCell::new();
    let (stack, net_runner) = embassy_net::new(
        net_device,
        embassy_net::Config::dhcpv4(Default::default()),
        RESOURCES.init(StackResources::new()),
        0x5eed_1234_abcd_0001,
    );
    spawner.spawn(net_task(net_runner).unwrap());

    let ssid = option_env!("WIFI_SSID").expect("build with WIFI_SSID");
    let pass = option_env!("WIFI_PASS").unwrap_or("");
    let t_join = Instant::now();
    loop {
        match control.join(ssid, JoinOptions::new(pass.as_bytes())).await {
            Ok(()) => break,
            Err(e) => {
                info!("join failed: {:?}", e);
                Timer::after(Duration::from_secs(1)).await;
            }
        }
    }
    stack.wait_config_up().await;
    let cfg = stack.config_v4().unwrap();
    info!("joined and DHCP in {} ms: {}", t_join.elapsed().as_millis(), cfg.address);
    let ntp_host = option_env!("NTP_HOST").unwrap_or("pool.ntp.org");
    if let Some((off, rtt)) = sync_clock(stack, ntp_host).await {
        ft8::UTC_OFF_NS.store(off, core::sync::atomic::Ordering::Relaxed);
        info!("SNTP {}: shortest round trip {} us, heap arena {} KB", ntp_host, rtt, ft8::heap_kb());
    }
    spawner.spawn(ntp_task(stack, ntp_host).unwrap());
    spawner.spawn(web::http_task(stack).unwrap());

    // SpyServer
    // the dial and the server are read at each connect (`config`: the host may change them while the board runs; the stream is left and made again then)
    // the TCP receive buffer: 16 KB is 0.17 s of IQ at 92 KB/s, more than a decode core 0 makes between two messages (`ft8::core0_help`)
    static RX: StaticCell<[u8; 16 * 1024]> = StaticCell::new();
    static TX: StaticCell<[u8; 1024]> = StaticCell::new();
    let (rx, tx) = (RX.init([0; 16 * 1024]), TX.init([0; 1024]));
    // a message body: the IQ ones are about 900 B at 23 kS/s, the device info and sync a few dozen
    let mut body = [0u8; 4 * 1024];
    // the slotter (and the producer it owns, lent to core 1 for an emit or a tail) lives across reconnections: a new stream's audio starts again at index 0, which
    // the slotter takes as a break (the open slot dropped, `Slotter::push`) while core 1 finishes what it holds. It was made per stream until 2026-12-06, and a
    // reconnection then freed a producer core 1 could still be reading (the first dial change from the host ended in a reboot)
    let mut slotter = rx::Slotter::new();
    loop {
        let cfg = config::get();
        // the radio's own audio over its network remote (`icom`): 8 kHz PCM straight to the slotter, the audio socket receiving into the TCP socket's buffer
        if cfg.source == config::Source::Icom {
            let mut st = icom::Stats { bytes: 0, lost: 0 };
            icom::session(stack, cfg.icom, &mut rx[..], &mut slotter, &mut st).await;
            Timer::after(Duration::from_secs(1)).await;
            continue;
        }
        let (dial, (o, port)) = (cfg.dial, cfg.spy);
        let server = IpEndpoint::new(Ipv4Address::new(o[0], o[1], o[2], o[3]).into(), port);
        let gen0 = config::GEN.load(core::sync::atomic::Ordering::Acquire);
        let mut s = TcpSocket::new(stack, rx, tx);
        s.set_timeout(Some(Duration::from_secs(15)));
        if let Err(e) = s.connect(server).await {
            info!("connect: {:?}", e);
            Timer::after(Duration::from_secs(2)).await;
            continue;
        }
        info!("connected to the SpyServer");
        let mut hello = [0u8; 4 + 11];
        hello[..4].copy_from_slice(&PROTOCOL_VERSION.to_le_bytes());
        hello[4..].copy_from_slice(b"rp2350-wifi");
        let _ = send_cmd(&mut s, CMD_HELLO, &hello).await;
        let (mut dev, mut sync) = (None::<[u32; 11]>, None::<[u32; 4]>);
        let mut failed = false;
        while dev.is_none() || sync.is_none() {
            let Ok((kind, _, size)) = read_header(&mut s).await else { failed = true; break };
            if size > body.len() || read_exact(&mut s, &mut body[..size]).await.is_err() {
                failed = true;
                break;
            }
            let w = |i: usize| u32::from_le_bytes(body[4 * i..4 * i + 4].try_into().unwrap());
            match kind {
                MSG_DEVICE_INFO => dev = Some(core::array::from_fn(w)),
                MSG_CLIENT_SYNC => sync = Some(core::array::from_fn(w)),
                _ => {}
            }
        }
        if failed {
            info!("handshake failed");
            s.abort();
            let _ = s.flush().await;
            Timer::after(Duration::from_secs(1)).await;
            continue;
        }
        let (dev, sync) = (dev.unwrap(), sync.unwrap());
        // the lowest rate of 12 kS/s or more: max_rate >> d for d in min..=max decimation stages (`Device::parse`)
        let (max_rate, d_max, d_min) = (dev[2], dev[4], dev[10]);
        let d = (d_min..=d_max).rev().find(|&d| (max_rate >> d) >= 12_000).unwrap_or(d_min);
        let rate = max_rate >> d;
        // the IQ's DC kept 5 kHz below the dial: the 8 kHz chain refuses a DC inside its audio (`IqError::TooCloseToDc`)
        let centre = dial - 5_000;
        info!(
            "device {} max {} S/s, bandwidth {} Hz, device centre {} Hz, can control {}: IQ at {} Hz, decimation {} -> {} S/s",
            dev[0], max_rate, dev[3], sync[2], sync[0], centre, d, rate
        );
        let ok = set(&mut s, SET_STREAMING_ENABLED, 0).await.is_ok()
            && set(&mut s, SET_IQ_FORMAT, FORMAT_INT16).await.is_ok()
            && set(&mut s, SET_IQ_FREQUENCY, centre).await.is_ok()
            && set(&mut s, SET_IQ_DECIMATION, d).await.is_ok()
            && set(&mut s, SET_STREAMING_MODE, STREAM_MODE_IQ_ONLY).await.is_ok()
            && send_cmd(&mut s, CMD_PING, &[]).await.is_ok();
        if !ok {
            s.abort();
            let _ = s.flush().await;
            continue;
        }
        loop {
            let Ok((kind, _, size)) = read_header(&mut s).await else { break };
            if size > body.len() || read_exact(&mut s, &mut body[..size]).await.is_err() {
                break;
            }
            if kind == MSG_PONG {
                break;
            }
        }
        let _ = set(&mut s, SET_STREAMING_ENABLED, 1).await;
        info!("streaming");
        slotter.new_stream(false);
        // the receiver: the stream's real rate is max_rate / 2^d (23 046.875 S/s here), built for a nearby rate that plans at 8 kHz and corrected by
        // the offset (found on the host: 23 040 S/s, the ratio 25 / 72)
        let real = max_rate as f64 / (1u32 << d) as f64;
        // only rates with a small ratio to 8 kHz are tried: a large one builds a filter that does not fit the heap
        let nominal = [23_040u32, 23_045].into_iter().find(|&r| {
            mfsk_core::iq::IqToAudio::with_audio_rate_block(
                mfsk_core::iq::IqStream::new(r, centre as f64, mfsk_core::iq::IqSampleFormat::Cs16),
                dial as f64,
                mfsk_core::iq::AudioRate::Hz8000,
                256,
            )
            .is_ok()
        });
        let Some(nominal) = nominal else {
            info!("no 8 kHz plan for {} S/s", real);
            continue;
        };
        let ppm = (real / nominal as f64 - 1.0) * 1e6;
        // a block of 256: the receiver pushes about 230 samples a message, and the default block's slack (136 KB) does not fit beside the cells store
        let mut rx = mfsk_core::iq::IqReceiver::new(mfsk_core::iq::IqStream::new(nominal, centre as f64, mfsk_core::iq::IqSampleFormat::Cs16))
            .with_block(256);
        // `RATE_OFFSET=1`: correct the rate offset in the front end (its fractional resampler is large: the receiver took 167 KB with it); without it the
        // audio's time runs `ppm` fast or slow and the clock readings (`set_time`, every second) keep the grid on UTC
        let heap_before = ft8::LIVE.load(core::sync::atomic::Ordering::Relaxed);
        if option_env!("RATE_OFFSET").is_some() {
            rx.set_rate_offset_ppm(ppm);
        }
        let ch = rx.add_audio_channel_at(dial as f64, mfsk_core::iq::AudioRate::Hz8000).expect("the 8 kHz channel");
        info!(
            "receiver: {} S/s as {} {:+.1} ppm (corrected: {}), heap {} KB before it, {} KB with it",
            real,
            nominal,
            ppm,
            option_env!("RATE_OFFSET").is_some(),
            heap_before / 1024,
            ft8::LIVE.load(core::sync::atomic::Ordering::Relaxed) / 1024
        );
        let mut slots = alloc::vec::Vec::new();
        let mut audio = alloc::vec::Vec::new();
        // the time anchor: the UTC of IQ sample 0, the smallest `arrival - elapsed` over the last 30 s (`AnchorEstimate`, the skimmer's and `live_cells`'s; one entry a
        // second, 31 x 16 B reserved here)
        let mut est = mfsk_core::slotgrid::AnchorEstimate::new(nominal, 30.0);
        let (mut bytes, mut lost) = (0usize, 0u32);
        let mut last_seq = None::<u32>;
        let mut t_rep = Instant::now();
        loop {
            // a new dial or server from the host: this stream is left and the next made with them (the open slot is lost, as on a broken stream)
            let g = config::GEN.load(core::sync::atomic::Ordering::Acquire);
            if g != gen0 {
                let c = config::get();
                if c.dial != dial || c.spy != (o, port) {
                    info!("the dial or the server changed: reconnecting");
                    break;
                }
            }
            let Ok((kind, seq, size)) = read_header(&mut s).await else { break };
            if size > body.len() || read_exact(&mut s, &mut body[..size]).await.is_err() {
                break;
            }
            let arrival = ft8::utc_now_ns();
            if kind != MSG_INT16_IQ {
                continue;
            }
            bytes += size;
            if let Some(l) = last_seq {
                // messages lost: the receiver's sample count moves on by their samples (`IqReceiver::gap`, as `live_cells` does), so the clock stays on them
                let missed = seq.wrapping_sub(l).wrapping_sub(1);
                if missed != 0 && missed < u32::MAX / 2 {
                    lost += missed;
                    rx.gap(missed as u64 * (size / 4) as u64);
                }
            }
            last_seq = Some(seq);
            rx.push_bytes(&body[..size], &mut slots);
            let n = rx.samples_in();
            let elapsed = rx.elapsed_ns(n);
            let best = est.push_elapsed(n, elapsed, arrival);
            let now = Instant::now();
            if n >= 2 * nominal as u64 || rx.utc_of(0).is_none() {
                rx.set_time(best + elapsed, n);
            }
            slotter.poll();
            // a socket with data waiting never yields (its read returns at once): let the USB task drain the log, or the pipe fills and the audio lines are
            // dropped (`DUMP`: 19 lines in 60 s before this)
            embassy_futures::yield_now().await;
            while let Some(k0) = rx.take_audio_from(ch, &mut audio) {
                slotter.push(k0, &audio, rx.utc_of_audio_at(0, mfsk_core::iq::AudioRate::Hz8000));
                audio.clear();
            }
            if (now - t_rep).as_secs() >= 15 {
                report(bytes / 15, lost, &slotter);
                bytes = 0;
                t_rep = now;
            }
        }
        info!("the stream ended; reconnecting");
        // the old session closed on the server's side before the next one (a SpyServer serves one controlling client: the next connect was refused until it timed out)
        s.abort();
        let _ = s.flush().await;
        Timer::after(Duration::from_secs(1)).await;
    }
}

/// The report line every 15 s (both sources): the stream's bytes a second and its losses, the dump and report pipes, the slots, both cores, the heap.
pub fn report(bytes_per_s: usize, lost: u32, slotter: &rx::Slotter) {
    web::SLOTS.store(slotter.slots_done(), core::sync::atomic::Ordering::Relaxed);
    web::DROPPED.store(slotter.slots_dropped(), core::sync::atomic::Ordering::Relaxed);
    info!(
        "net: {} B/s, lost {}; dump lines dropped {}, report lines dropped {}; slots decoded {}, dropped {}; core 1: phase {}, waiting for a store {}, steps {}, stack {} B of {}; core 0 stack {} B of {}; slotter {}; heap {} KB (peak {} KB)",
        bytes_per_s,
        lost,
        DUMP_DROPPED.load(core::sync::atomic::Ordering::Relaxed),
        LOG_DROPPED.load(core::sync::atomic::Ordering::Relaxed),
        slotter.slots_done(),
        slotter.slots_dropped(),
        ft8::PHASE.load(core::sync::atomic::Ordering::Relaxed),
        ft8::CORE1_WAITING.load(core::sync::atomic::Ordering::Relaxed),
        ft8::CORE1_STEP.load(core::sync::atomic::Ordering::Relaxed),
        core1_stack_used(),
        CORE1_STACK_LEN.load(core::sync::atomic::Ordering::Relaxed),
        core0_stack_used(),
        core0_stack_size(),
        slotter,
        ft8::LIVE.load(core::sync::atomic::Ordering::Relaxed) / 1024,
        ft8::PEAK.load(core::sync::atomic::Ordering::Relaxed) / 1024
    );
}

static CORE1_STACK_LO: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);
static CORE1_STACK_LEN: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);
static CORE0_STACK_LO: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);
/// Core 0's stack used at most (bytes) up to the top of RAM, from the paint.
fn core0_stack_used() -> usize {
    let lo = CORE0_STACK_LO.load(core::sync::atomic::Ordering::Relaxed);
    let mut a = lo;
    while a < 0x2008_0000 && unsafe { core::ptr::read_volatile(a as *const u32) } == 0xA5A5_A5A5 {
        a += 4;
    }
    0x2008_0000 - a
}
fn core0_stack_size() -> usize {
    0x2008_0000 - CORE0_STACK_LO.load(core::sync::atomic::Ordering::Relaxed)
}

/// Core 1's stack used at most (bytes), from the paint.
fn core1_stack_used() -> usize {
    let (lo, len) = (CORE1_STACK_LO.load(core::sync::atomic::Ordering::Relaxed), CORE1_STACK_LEN.load(core::sync::atomic::Ordering::Relaxed));
    let mut a = lo;
    while a < lo + len && unsafe { core::ptr::read_volatile(a as *const u8) } == 0xA5 {
        a += 1;
    }
    lo + len - a
}

/// A HardFault on either core: its PC recorded and the chip to BOOTSEL (the default handler spins: core 1 stopped and core 0 went on, dropping every slot).
#[cortex_m_rt::exception]
unsafe fn HardFault(ef: &cortex_m_rt::ExceptionFrame) -> ! {
    // the whole record, in `.uninit` RAM (kept across the reboot to BOOTSEL and the next boot's start-up, which zeroes only `.bss`): the core, PC, LR, the SP at the
    // fault (the frame's address plus its 32 bytes), xPSR, the fault status and address registers, MSPLIM
    let core = unsafe { core::ptr::read_volatile(0xd000_0000 as *const u32) } & 1;
    let r = |a: u32| unsafe { core::ptr::read_volatile(a as *const u32) };
    let rec = [
        core,
        ef.pc(),
        ef.lr(),
        ef as *const _ as u32 + 32,
        ef.xpsr(),
        r(0xe000_ed28),
        r(0xe000_ed2c),
        r(0xe000_ed34),
        r(0xe000_ed38),
        cortex_m::register::msplim::read(),
    ];
    unsafe {
        let f = &mut *core::ptr::addr_of_mut!(FAULT);
        let w = f.as_mut_ptr() as *mut u32;
        let mut sum = FAULT_MAGIC;
        for (i, v) in rec.iter().enumerate() {
            core::ptr::write_volatile(w.add(1 + i), *v);
            sum ^= v.rotate_left(i as u32 + 1);
        }
        core::ptr::write_volatile(w, FAULT_MAGIC);
        core::ptr::write_volatile(w.add(11), sum);
    }
    die_with(2, core, ef.pc())
}

const FAULT_MAGIC: u32 = 0x4641_5554;
/// The last HardFault's record ([`HardFault`]): magic, ten words, a checksum.
#[unsafe(link_section = ".uninit.FAULT")]
static mut FAULT: core::mem::MaybeUninit<[u32; 12]> = core::mem::MaybeUninit::uninit();

/// The record a HardFault left, if it is whole (the magic and the checksum); cleared once read.
fn fault_record() -> Option<[u32; 10]> {
    unsafe {
        let w = (*core::ptr::addr_of_mut!(FAULT)).as_mut_ptr() as *mut u32;
        if core::ptr::read_volatile(w) != FAULT_MAGIC {
            return None;
        }
        let mut rec = [0u32; 10];
        let mut sum = FAULT_MAGIC;
        for (i, v) in rec.iter_mut().enumerate() {
            *v = core::ptr::read_volatile(w.add(1 + i));
            sum ^= v.rotate_left(i as u32 + 1);
        }
        core::ptr::write_volatile(w, 0);
        (core::ptr::read_volatile(w.add(11)) == sum).then_some(rec)
    }
}

/// WATCHDOG SCRATCH0 / 1 (the reboot to BOOTSEL keeps SCRATCH2 / 3 for itself): what stopped the last run, printed at the next boot.
const SCRATCH: usize = 0x400d_800c;
pub fn die(kind: u32, a: u32) -> ! {
    die_with(kind, 0, a)
}
/// [`die`] with 20 bits of `extra` beside the kind: `0x7a` in the top byte, the kind in the next 4 bits.
fn die_with(kind: u32, extra: u32, a: u32) -> ! {
    unsafe {
        core::ptr::write_volatile(SCRATCH as *mut u32, 0x7a << 24 | (kind & 15) << 20 | (extra & 0xf_ffff));
        core::ptr::write_volatile((SCRATCH + 4) as *mut u32, a);
    }
    embassy_rp::rom_data::reset_to_usb_boot(0, 0);
    loop {
        cortex_m::asm::nop();
    }
}
fn last_stop() -> Option<(u32, u32, u32)> {
    let k = unsafe { core::ptr::read_volatile(SCRATCH as *const u32) };
    let a = unsafe { core::ptr::read_volatile((SCRATCH + 4) as *const u32) };
    unsafe { core::ptr::write_volatile(SCRATCH as *mut u32, 0) };
    (k >> 24 == 0x7a).then_some(((k >> 20) & 15, k & 0xf_ffff, a))
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    // the file too, in the record's 20 spare bits: its name's first two letters (7 bits each) and its length (6 bits), e.g. `tx` 5 for `tx.rs`
    let (file, line) = info.location().map_or(("", 0), |l| (l.file(), l.line()));
    let name = file.rsplit('/').next().unwrap_or("").as_bytes();
    let c = |i: usize| name.get(i).copied().unwrap_or(b'?') as u32 & 0x7f;
    die_with(1, c(0) << 13 | c(1) << 6 | (name.len() as u32 & 63), line)
}

/// The recorded slots of a bench build (`BENCH=<file>`, `make_bench_slots.py`); empty otherwise.
#[cfg(bench)]
static BENCH_SLOTS: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/bench.raw"));

/// The bench (`BENCH=<file>`): the decoder of this board fed recorded slots from flash at the pace of the air, with no Wi-Fi, SpyServer or IQ: the same input every
/// build (`docs/notes/EMBEDDED_WORKFLOW.md`, "Developing a decoder on a board"). The receiver is built as on air (its heap is the run's) and not fed. The audio is given
/// in pieces of 256 samples every 32 ms (about the IQ messages' cadence), each followed by the network loop's `poll` and core 0's emit share; the slots keep their recorded
/// UTC (the clock is set so that the first slot starts 2 s after the audio, which warms the level up on that slot's first 2 s), and are played again and again.
/// The FT4 bench (`BENCH=<file>` with `PROTO=ft4`; the file from `mfsk-core/examples/pico_ft4.rs --bench`): 7.5 s slots of 8 kHz audio from flash at the pace of
/// the air, as [`bench_run`] does for FT8. Layout: `b"BNC4"`, u32 slots, i64 UTC of the first slot (ms, on the 7.5 s grid), each slot's 60 000 samples.
#[cfg(bench)]
async fn bench_run4() -> ! {
    use core::sync::atomic::Ordering::Relaxed;
    let n = u32::from_le_bytes(BENCH_SLOTS[4..8].try_into().unwrap()) as usize;
    let first_ms = i64::from_le_bytes(BENCH_SLOTS[8..16].try_into().unwrap());
    let audio = &BENCH_SLOTS[16..];
    assert!(&BENCH_SLOTS[..4] == b"BNC4" && audio.len() == n * 120_000, "BENCH: an FT4 slots file");
    let sample = |k: usize| -> f32 {
        let i = 2 * (k % (n * 60_000));
        let v = i16::from_le_bytes([audio[i], audio[i + 1]]) as f32;
        if option_env!("BENCH_FIXED").is_some() { v } else { v / 32_768.0 }
    };
    info!("bench: {} FT4 slots from UTC {} ms, heap {} KB", n, first_ms, ft8::LIVE.load(Relaxed) / 1024);
    // audio index 16 000 (2 s in: the warm-up is slot 0's first 2 s) is slot 0's start
    let anchor = first_ms * 1_000_000 - 2_000_000_000;
    let t0 = Instant::now();
    ft8::UTC_OFF_NS.store(anchor - t0.as_micros() as i64 * 1_000, Relaxed);
    let mut slotter = ft4::Slotter::new();
    slotter.new_stream(option_env!("BENCH_FIXED").is_some());
    let mut piece = [0f32; 256];
    let (mut k, mut t_rep) = (0u64, Instant::now());
    loop {
        let due = t0 + Duration::from_micros((k + 256) * 125);
        Timer::at(due).await;
        for (j, v) in piece.iter_mut().enumerate() {
            let i = k as usize + j;
            *v = sample(if i < 16_000 { i } else { i - 16_000 });
        }
        slotter.poll();
        slotter.push(k, &piece, Some(anchor));
        k += 256;
        let now = Instant::now();
        if (now - t_rep).as_secs() >= 15 {
            info!(
                "bench: slots decoded {}, dropped {}; core 1 stack {} B of {}; core 0 stack {} B of {}; slotter {}; heap {} KB (peak {} KB); late {} ms",
                slotter.slots_done,
                slotter.slots_dropped,
                core1_stack_used(),
                CORE1_STACK_LEN.load(Relaxed),
                core0_stack_used(),
                core0_stack_size(),
                slotter.state(),
                ft8::LIVE.load(Relaxed) / 1024,
                ft8::PEAK.load(Relaxed) / 1024,
                (now - due).as_millis()
            );
            t_rep = now;
        }
    }
}

#[cfg(bench)]
async fn bench_run() -> ! {
    use core::sync::atomic::Ordering::Relaxed;
    let n = u32::from_le_bytes(BENCH_SLOTS[4..8].try_into().unwrap()) as usize;
    let first_s = i64::from_le_bytes(BENCH_SLOTS[8..16].try_into().unwrap());
    let audio = &BENCH_SLOTS[16..];
    assert!(&BENCH_SLOTS[..4] == b"BNCH" && audio.len() == n * 240_000, "BENCH: the slots file");
    let sample = |k: usize| -> f32 {
        let i = 2 * (k % (n * 120_000));
        // with `BENCH_FIXED` at the 16-bit scale, as an Icom radio's PCM comes (the fixed level is gain 1); otherwise scaled to +-1, as the IQ receiver's audio
        let v = i16::from_le_bytes([audio[i], audio[i + 1]]) as f32;
        if option_env!("BENCH_FIXED").is_some() { v } else { v / 32_768.0 }
    };
    // the receiver as on air: its memory is part of the run's
    let mut rx = mfsk_core::iq::IqReceiver::new(mfsk_core::iq::IqStream::new(23_040, 7_036_000.0, mfsk_core::iq::IqSampleFormat::Cs16)).with_block(256);
    let _ch = rx.add_audio_channel_at(7_041_000.0, mfsk_core::iq::AudioRate::Hz8000).expect("the 8 kHz channel");
    info!("bench: {} slots from UTC {}, heap {} KB with the receiver", n, first_s, ft8::LIVE.load(Relaxed) / 1024);
    // audio index 16 000 (2 s in: the warm-up is slot 0's first 2 s) is slot 0's start
    let anchor = first_s * 1_000_000_000 - 2_000_000_000;
    let t0 = Instant::now();
    ft8::UTC_OFF_NS.store(anchor - t0.as_micros() as i64 * 1_000, Relaxed);
    let mut slotter = ft8::Slotter::new();
    // `BENCH_FIXED=1`: the slots at a fixed level (gain 1, full-scale headroom: an Icom radio's stream), as `icom` runs; otherwise the level learned per parity (a
    // SpyServer's)
    slotter.new_stream(option_env!("BENCH_FIXED").is_some());
    let mut piece = [0f32; 256];
    let (mut k, mut t_rep) = (0u64, Instant::now());
    loop {
        // the piece of audio that ends now (index k + 256 at 8 kHz)
        let due = t0 + Duration::from_micros((k + 256) * 125);
        Timer::at(due).await;
        // the warm-up is slot 0's start, then the slots in order from slot 0 again
        for (j, v) in piece.iter_mut().enumerate() {
            let i = k as usize + j;
            *v = sample(if i < 16_000 { i } else { i - 16_000 });
        }
        slotter.poll();
        ft8::core0_help();
        slotter.push(k, &piece, Some(anchor));
        k += 256;
        let now = Instant::now();
        if (now - t_rep).as_secs() >= 15 {
            info!(
                "bench: slots decoded {}, dropped {}; core 1: phase {}, steps {}, stack {} B of {}; core 0 stack {} B of {}; slotter {}; heap {} KB (peak {} KB); late {} ms",
                slotter.slots_done,
                slotter.slots_dropped,
                ft8::PHASE.load(Relaxed),
                ft8::CORE1_STEP.load(Relaxed),
                core1_stack_used(),
                CORE1_STACK_LEN.load(Relaxed),
                core0_stack_used(),
                core0_stack_size(),
                slotter.state(),
                ft8::LIVE.load(Relaxed) / 1024,
                ft8::PEAK.load(Relaxed) / 1024,
                (now - due).as_millis()
            );
            t_rep = now;
        }
    }
}
