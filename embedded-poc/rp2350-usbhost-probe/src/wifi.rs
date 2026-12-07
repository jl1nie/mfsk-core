//! Wi-Fi for the log: join, DHCP, then one task that drains `udp_log`'s ring to `LOG_HOST:LOG_PORT` as UDP datagrams.
//! Build-time settings (environment, never written to a file): `WIFI_SSID`, `WIFI_PASS`, `LOG_HOST` (a.b.c.d), `LOG_PORT` (default 9999).
//! The cyw43 firmware is `embassy/cyw43-firmware/` (from `get-embassy.sh`).

use cyw43::{JoinOptions, aligned_bytes};
use cyw43_pio::{DEFAULT_CLOCK_DIVIDER, PioSpi};
use defmt::{info, unwrap};
use embassy_executor::Spawner;
use embassy_net::udp::UdpSocket;
use embassy_net::wire::ListenSocketAddr;
use embassy_net::{Stack, StackStorage, StaticPool};
use embassy_rp::clocks::RoscRng;
use embassy_rp::{Peri, dma};
use embassy_rp::gpio::{Level, Output};
use embassy_rp::peripherals::{DMA_CH0, DMA_CH1, PIN_23, PIN_24, PIN_25, PIN_29, PIO0};
use embassy_rp::pio::Pio;
use embassy_time::{Duration, Timer};
use static_cell::{ConstStaticCell, StaticCell};

use crate::Irqs;
use crate::udp_log;

#[embassy_executor::task]
async fn cyw43_task(
    runner: cyw43::Runner<'static, cyw43::SpiBus<Output<'static>, PioSpi<'static, PIO0, 0>>, cyw43::Cyw43439>,
) -> ! {
    runner.run().await
}

#[embassy_executor::task]
async fn net_task(mut runner: embassy_net::Runner<'static>) -> ! {
    runner.run().await
}

/// `a.b.c.d` -> octets, at build time's value; a bad one is a compile-time panic.
const fn parse_ip(s: &str) -> [u8; 4] {
    let b = s.as_bytes();
    let (mut out, mut n, mut i, mut any) = ([0u8; 4], 0usize, 0usize, false);
    let mut cur: u32 = 0;
    while i < b.len() {
        let c = b[i];
        if c == b'.' {
            assert!(any && n < 3, "LOG_HOST must be a.b.c.d");
            out[n] = cur as u8;
            n += 1;
            cur = 0;
            any = false;
        } else {
            assert!(c >= b'0' && c <= b'9', "LOG_HOST must be a.b.c.d");
            cur = cur * 10 + (c - b'0') as u32;
            assert!(cur < 256, "LOG_HOST octet over 255");
            any = true;
        }
        i += 1;
    }
    assert!(any && n == 3, "LOG_HOST must be a.b.c.d");
    out[3] = cur as u8;
    out
}

const fn parse_port(s: &str) -> u16 {
    let b = s.as_bytes();
    let (mut v, mut i) = (0u32, 0usize);
    while i < b.len() {
        assert!(b[i] >= b'0' && b[i] <= b'9', "LOG_PORT must be a number");
        v = v * 10 + (b[i] - b'0') as u32;
        assert!(v < 65536, "LOG_PORT over 65535");
        i += 1;
    }
    v as u16
}

#[embassy_executor::task]
async fn log_task(stack: Stack<'static>, host: [u8; 4], port: u16) -> ! {
    let mut socket = unwrap!(UdpSocket::new(stack));
    unwrap!(socket.bind(9998, ListenSocketAddr::UNSPECIFIED));
    let dest = (core::net::Ipv4Addr::new(host[0], host[1], host[2], host[3]), port);
    let mut buf = [0u8; udp_log::DATAGRAM];
    let mut told = 0;
    loop {
        let n = udp_log::take(&mut buf);
        if n == 0 {
            // say once per change that the ring was full and frames were lost before Wi-Fi came up
            let d = udp_log::dropped();
            if d != told {
                told = d;
                info!("log ring was full: {} frames dropped so far", d);
            }
            Timer::after(Duration::from_millis(50)).await;
            continue;
        }
        let _ = socket.send_slice(&buf[..n], dest).await;
        // paced: a burst of datagrams took the S3 off its network once
        Timer::after(Duration::from_millis(5)).await;
    }
}

/// Bring Wi-Fi up and start the log task. Returns when the link and DHCP are up.
#[allow(clippy::too_many_arguments)]
pub async fn start(
    spawner: Spawner,
    pio0: Peri<'static, PIO0>,
    pin23: Peri<'static, PIN_23>,
    pin25: Peri<'static, PIN_25>,
    pin24: Peri<'static, PIN_24>,
    pin29: Peri<'static, PIN_29>,
    dma0: Peri<'static, DMA_CH0>,
    dma1: Peri<'static, DMA_CH1>,
) {
    let ssid = option_env!("WIFI_SSID").expect("build with WIFI_SSID");
    let pass = option_env!("WIFI_PASS").expect("build with WIFI_PASS");
    const HOST: [u8; 4] = parse_ip(match option_env!("LOG_HOST") {
        Some(h) => h,
        None => "0.0.0.0",
    });
    const PORT: u16 = parse_port(match option_env!("LOG_PORT") {
        Some(p) => p,
        None => "9999",
    });

    let mut rng = RoscRng;
    let fw = aligned_bytes!("../embassy/cyw43-firmware/43439A0.bin");
    let clm = aligned_bytes!("../embassy/cyw43-firmware/43439A0_clm.bin");
    let nvram = aligned_bytes!("../embassy/cyw43-firmware/nvram_rp2040.bin");

    let pwr = Output::new(pin23, Level::Low);
    let cs = Output::new(pin25, Level::High);
    let mut pio = Pio::new(pio0, Irqs);
    let spi = PioSpi::new(
        &mut pio.common,
        pio.sm0,
        DEFAULT_CLOCK_DIVIDER,
        pio.irq0,
        cs,
        pin24,
        pin29,
        dma::Channel::new(dma0, Irqs),
        dma::Channel::new(dma1, Irqs),
    );

    static STATE: ConstStaticCell<cyw43::State> = ConstStaticCell::new(cyw43::State::new());
    let (net_device, mut control, runner) = cyw43::new(STATE.take(), pwr, spi, fw, nvram).await;
    spawner.spawn(unwrap!(cyw43_task(runner)));
    control.init(clm, cyw43::Config::default()).await;
    control.set_power_management(cyw43::PowerManagementMode::PowerSave).await;

    let seed = rng.next_u64();
    static STACK: StaticCell<StackStorage> = StaticCell::new();
    static POOL: ConstStaticCell<StaticPool<{ cyw43::RX_BUF_SIZE }, 16, { cyw43::RX_BUF_ALIGN }>> =
        ConstStaticCell::new(StaticPool::new());
    let (stack, runner) = Stack::new(STACK.init(StackStorage::new()), POOL.take(), seed);
    static DEVICE: StaticCell<cyw43::NetDriver<'static>> = StaticCell::new();
    let iface = unwrap!(stack.add_iface_borrowed(DEVICE.init(net_device)));
    unwrap!(iface.set_dhcpv4(Some(Default::default())));
    spawner.spawn(unwrap!(net_task(runner)));

    while let Err(err) = control.join(ssid, JoinOptions::new(pass.as_bytes())).await {
        info!("join failed: {:?}", err);
    }
    iface.wait_link_up().await;
    iface.wait_config_up().await;
    info!("Wi-Fi up; the log goes to {}.{}.{}.{}:{}", HOST[0], HOST[1], HOST[2], HOST[3], PORT);
    spawner.spawn(unwrap!(log_task(stack, HOST, PORT)));
}
