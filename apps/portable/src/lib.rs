// SPDX-License-Identifier: GPL-3.0-only
//! `mfsk-portable`: the Pi Zero 2 W's SOTA / POTA activation app, built and run on the host first so the function can be judged before the architecture is tuned
//! (`docs/notes/ZERO2W_WEB_UI.md`). The decoder is `mfsk-serve`'s slot flow, the QSO machines and the web wire are `mfsk-app-shared`'s (the Pico's, from the same source files).

pub mod air;
pub mod audio;
pub mod cat;
pub mod clock;
pub mod engine;
pub mod icomnet;
pub mod logbook;
pub mod mockradio;
pub mod radio;
pub mod server;
pub mod tally;
