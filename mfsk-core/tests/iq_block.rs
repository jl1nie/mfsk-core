// SPDX-License-Identifier: GPL-3.0-only
//! The IQ chain's block (`IqToAudio::with_audio_rate_block`, `IqReceiver::with_block`): the audio is the same to the bit for any block, and a small block
//! takes a fraction of the memory. For a microcontroller that pushes a few hundred samples at a time (a Pico 2 W taking a SpyServer's IQ over Wi-Fi:
//! the default block's 136 KB did not fit its heap beside the FT8 cells store). **Fails if** the block changes a sample of the output (a filter whose
//! history compaction or chunking depends on it), or a small block keeps the default's memory (the slack not taken from the block).

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

use mfsk_core::iq::{AudioRate, DEFAULT_BLOCK, IqReceiver, IqSampleFormat, IqStream, IqToAudio};

/// Bytes live on the heap, for the memory assertion (the tests of this binary take `LOCK` so that one's allocations are not counted in another's).
struct Counting;
static LIVE: AtomicUsize = AtomicUsize::new(0);
static LOCK: Mutex<()> = Mutex::new(());
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        LIVE.fetch_add(l.size(), Ordering::Relaxed);
        unsafe { System.alloc(l) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        LIVE.fetch_sub(l.size(), Ordering::Relaxed);
        unsafe { System.dealloc(p, l) }
    }
}
#[global_allocator]
static A: Counting = Counting;

const DIAL: f64 = 7_074_000.0;

/// Interleaved `i16` IQ: a tone at audio 1 500 Hz and noise from a fixed seed, `n` samples at `fs`, the IQ centre 5 kHz under the dial.
fn iq(fs: u32, n: usize) -> Vec<i16> {
    let mut x = 0x1234_5678u32;
    let mut noise = move || {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        (x as f32 / u32::MAX as f32 - 0.5) * 2_000.0
    };
    let f = 5_000.0 + 1_500.0;
    (0..n)
        .flat_map(|k| {
            let ph = std::f64::consts::TAU * f * k as f64 / fs as f64;
            [
                (8_000.0 * ph.cos() as f32 + noise()) as i16,
                (8_000.0 * ph.sin() as f32 + noise()) as i16,
            ]
        })
        .collect()
}

/// The front end's 8 kHz audio for `iq` pushed in pieces of `piece` samples, built with `block`, and its heap.
fn front_end(fs: u32, iq: &[i16], block: usize, piece: usize) -> (Vec<f32>, usize) {
    let before = LIVE.load(Ordering::Relaxed);
    let mut fe = IqToAudio::with_audio_rate_block(
        IqStream::new(fs, DIAL - 5_000.0, IqSampleFormat::Cs16),
        DIAL,
        AudioRate::Hz8000,
        block,
    )
    .expect("front end");
    let heap = LIVE.load(Ordering::Relaxed) - before;
    let mut out = Vec::new();
    for p in iq.chunks(2 * piece) {
        fe.push_cs16(p, &mut out);
    }
    (out, heap)
}

#[test]
fn a_small_block_gives_the_same_audio_in_less_memory() {
    let _g = LOCK.lock().unwrap();
    for fs in [23_040u32, 48_000] {
        let x = iq(fs, 3 * fs as usize);
        let (want, big) = front_end(fs, &x, DEFAULT_BLOCK, 9_973);
        for (block, piece) in [(256usize, 221usize), (512, 9_973), (1, 37)] {
            let (got, small) = front_end(fs, &x, block, piece);
            assert_eq!(got.len(), want.len(), "{fs} S/s, block {block}");
            assert!(
                got.iter()
                    .zip(&want)
                    .all(|(a, b)| a.to_bits() == b.to_bits()),
                "{fs} S/s: block {block} (pieces of {piece}) changed the audio"
            );
            if block == 256 {
                assert!(
                    small * 4 < big,
                    "{fs} S/s: block 256 keeps {small} B against the default's {big} B"
                );
            }
        }
    }
}

#[test]
fn a_receiver_with_a_small_block_puts_out_the_same_audio() {
    let _g = LOCK.lock().unwrap();
    let fs = 23_040u32;
    let x = iq(fs, 2 * fs as usize);
    let run = |block: Option<usize>| {
        let stream = IqStream::new(fs, DIAL - 5_000.0, IqSampleFormat::Cs16);
        let mut rx = match block {
            Some(b) => IqReceiver::new(stream).with_block(b),
            None => IqReceiver::new(stream),
        };
        let ch = rx
            .add_audio_channel_at(DIAL, AudioRate::Hz8000)
            .expect("channel");
        let (mut slots, mut audio, mut buf) = (Vec::new(), Vec::new(), Vec::new());
        for p in x.chunks(2 * 230) {
            let bytes: Vec<u8> = p.iter().flat_map(|v| v.to_le_bytes()).collect();
            rx.push_bytes(&bytes, &mut slots);
            while let Some(_k) = rx.take_audio_from(ch, &mut buf) {
                audio.append(&mut buf);
            }
        }
        audio
    };
    let want = run(None);
    let got = run(Some(256));
    assert!(!want.is_empty());
    assert_eq!(got.len(), want.len());
    assert!(
        got.iter()
            .zip(&want)
            .all(|(a, b)| a.to_bits() == b.to_bits()),
        "the receiver's block changed its audio"
    );
}
