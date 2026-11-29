//! Shared UI state across `decode_pipeline` (writer) and `display`
//! (reader). Single `Mutex<UiState>` — coarse-grained but the lock
//! holds for ≪1 ms each side (push 1 row / paint 4 fields).
//!
//! Phase 3 scope: `decoded` ring + `status` only. Waterfall row
//! injection lands in a follow-up iteration once stage 1 surfaces a
//! per-slot averaged spectrum.

use core::sync::atomic::{AtomicU32, Ordering};

use heapless::String;
use std::sync::Mutex;

/// Single decoded FT8 message row, ready to render.
#[derive(Clone, Debug)]
pub struct DecodedRow {
    /// Audio offset (Hz). 200..3000 in practice.
    pub df_hz: u16,
    /// SNR (dB), clamped to i8 range. WSJT-X-style 2-digit signed.
    pub snr_db: i8,
    /// Hard-error count from BP — useful for marking borderline
    /// decodes (`!` if ≥ 24).
    pub hard_errors: u8,
    /// This decode's DT, in tenths of a second, clamped.
    ///
    /// **Per station, because the median cannot answer the question it
    /// is asked.** A grid that is half a second out puts every station
    /// at the same offset; stations whose own clocks are loose scatter
    /// around the grid. One number in the middle looks identical in
    /// both cases, and the difference decides whether to move the grid
    /// at all (the per-slot DT servo this project removed on
    /// 2026-09-05 was feeding on exactly that ambiguity).
    ///
    /// Tenths rather than a float: the row is a UI value, ±2.5 s fits
    /// an `i8`, and the decoder's own resolution here is coarser than
    /// 0.1 s anyway.
    pub dt_ds: i8,
    /// Decoded text. WSJT-X 77-bit packed messages fit in 22 chars.
    pub msg: String<22>,
    /// Latest slot in which this message decoded (refreshed on every
    /// re-detection — used to keep the row "alive" in the LRU dedupe).
    pub slot_seq: u32,
    /// Slot in which the message **first** appeared. The renderer
    /// highlights rows where `first_seq == max_visible_slot_seq` so
    /// genuinely-new callsigns flash the highlight while a recurring
    /// QSO (same callsigns each slot in a `wav_sim` loop) draws plain.
    pub first_seq: u32,
    /// The decode came **after** its slot was published (the cells flow's late path, a few seconds after the window path's rows): the list marks it with a trailing `+`.
    pub late: bool,
}

/// One decode as any receiver reports it, in the decoder's own units —
/// the input to [`UiState::publish_slot`].
#[derive(Clone, Copy, Debug)]
pub struct SlotDecode<'a> {
    /// Audio frequency, Hz.
    pub freq_hz: f32,
    /// SNR, dB. Non-finite when the decoder has none to give.
    pub snr_db: f32,
    /// Time offset, s.
    pub dt_sec: f32,
    /// The rendered message.
    pub text: &'a str,
    /// BP hard errors; 0 for decoders without them (WSPR's Fano).
    pub hard_errors: u32,
}

/// Status-bar fields. All optional so the bar renders during boot
/// before peripherals are up.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct StatusInfo {
    /// The receiver this boot is running ("FT8", "FT4", "WSPR", "FST4").
    /// Set by the board from its boot mode. `None` draws `----`, never
    /// a guess: the bar used to hard-code "FT8", which was right only
    /// until one CoreS3 image carried four receivers on one screen.
    pub mode: Option<&'static str>,
    /// Rig audio band centre (Hz). e.g. 7_074_000 for FT8 40 m.
    pub rig_freq_hz: Option<u32>,
    /// "USB" / "USB-D" / "FM" — IC-705 mode string.
    pub rig_mode: Option<String<8>>,
    /// UTC second-of-day (0..86400). Updated by time_sync.
    pub utc_sod: Option<u32>,
    /// Current free heap (KB) — sanity gauge during dev.
    pub free_heap_kb: u32,
}

/// Single waterfall row — [`WF_COLS`] palette indices (0..15) covering
/// the audio band — 200..3000 Hz on the CoreS3 (11.7 Hz a column),
/// 200..2700 Hz where the rows come from FT8's stage 1.
/// Must match `embedded_shared::pipeline::WF_ROW_LEN`. The two crates
/// do not depend on each other, so this is a hand-kept pair; the
/// producer's `decimate_pair_to_wf` fills exactly this many columns.
pub const WF_COLS: usize = 240;
pub type WfLine = [u8; WF_COLS];

/// Waterfall depth — 100 rows fits the on-screen 100 px region; with
/// 1 row per FT8 slot that's ~25 min of band history.
pub const WF_DEPTH: usize = 100;

/// Bounded ring of decoded rows. Newest at the back. Capacity 16
/// covers >2 slots of qso3-busy density (= 7 decodes/slot) without
/// dropping; UI picks the trailing 7 to render.
pub struct UiState {
    /// LRU-ordered decode list — oldest at index 0, most-recently
    /// updated at the back. Vec (not Deque) so `push_decode` can
    /// search-and-remove existing entries in place to dedupe by msg.
    decoded: heapless::Vec<DecodedRow, 16>,
    /// When each row of `decoded` was last heard, index for index —
    /// stamped here by [`Self::push_decode`], never by a receiver. Kept
    /// beside the rows rather than in them so the row type the other
    /// boards build is unchanged.
    heard_at: heapless::Vec<std::time::Instant, 16>,
    /// The booted mode's slot period — see [`Self::decoded_current_iter`].
    slot_period: Option<core::time::Duration>,
    /// Slots published through [`Self::publish_slot`]; fills the rows'
    /// `slot_seq`/`first_seq` so a receiver need not count.
    published: u32,
    /// Rows pushed in all — with the length and the current-row mask,
    /// what tells the panel the list has changed.
    decoded_seq: u32,
    waterfall: heapless::Deque<WfLine, WF_DEPTH>,
    /// One flag per retained waterfall row: was it the first pair of a
    /// slot? 100 bytes, kept beside the rows rather than inside them
    /// because `WfLine` is a plain `[u8; WF_COLS]` the renderer reads
    /// as palette indices.
    wf_slot_start: heapless::Deque<bool, WF_DEPTH>,
    pub status: StatusInfo,
    /// What the cold grid acquisition is doing, or empty.
    ///
    /// It shares the TX strip and takes precedence while set. The
    /// acquisition takes a 25 s capture and a dozen seconds of
    /// arithmetic, during which nothing decodes — and the only thing
    /// on screen that could say why was the one-character grid anchor
    /// in the link bar, which says what the grid *is* (`r`, `-`), not
    /// that something is under way to change it. An operator cannot
    /// tell a receiver that is working on it from one that has stopped.
    acq_line: String<32>,
    /// QSO FSM intent line — formatted by `qso::format_tx_line`.
    /// Empty until the first auto-CQ fires.
    tx_line: String<48>,
    /// Bumped each time `tx_line` changes so the display loop can
    /// repaint the TX strip independent of the WF / decode list.
    tx_seq: AtomicU32,
    /// Bumped by writers when state changes; readers compare against
    /// their last-rendered seq to skip the LCD push when nothing new.
    /// `AtomicU32` so the dirty check itself doesn't need the mutex.
    dirty_seq: AtomicU32,
    /// Monotonic count of `push_waterfall` calls. Used by the
    /// display loop as a fingerprint that *keeps advancing* once the
    /// 100-row ring is full — `Deque::len()` plateaus at WF_DEPTH and
    /// is therefore not a usable trigger after the first ~8 seconds.
    wf_push_seq: AtomicU32,

    // ── Phase 1.7-Stick operation state (menu UX + QSO config) ─────
    /// Modal menu visibility — when true, display overlay paints the
    /// menu box on top of the WF region and BtnB/BtnA events route to
    /// `MenuState::handle_event` instead of the legacy boot-mode flip.
    pub menu_visible: bool,
    /// Currently-highlighted menu item (0..MENU_ITEM_COUNT-1).
    pub menu_selected: u8,
    /// Index into the 11-band preset table (`ui::menu::BANDS`).
    /// Persisted in NVS as `"last_band_idx"`. Default 4 = 20m FT8.
    pub current_band_idx: u8,
    /// Last auto-DF result in Hz (200..2700). 0 = no DF chosen yet
    /// (TX scheduler falls back to 1500 Hz default in that case).
    pub current_df_hz: u16,
    /// Auto-CQ master gate — mirrors `qso::auto_cq_enabled` so the
    /// menu render path can read without taking the QSO lock.
    /// Toggled together with the FSM field by the menu activate path.
    pub auto_cq_enabled: bool,
    /// Qso-mode demo toggle (BtnA long-press). When true, the audio
    /// layer swaps both decoder input and speaker output for the
    /// baked-in `qso3_busy.wav` and TX is suppressed — gives a
    /// deterministic decode demo when ambient acoustic conditions
    /// kill the live WebFT8-to-mic path. Reset to false at boot;
    /// not persisted to NVS.
    pub demo_mode_enabled: bool,
    /// Cursor over the decoded-list (Phase 1.7.2). `None` = no
    /// selection (display loop won't draw a cursor); `Some(i)` =
    /// highlight row `i` (0 = newest visible, increases toward older).
    /// BtnB short outside the menu advances; BtnA short calls
    /// `qso::call_station(dx)` after parsing the row's msg text.
    /// Cleared when the underlying decode ring shrinks below `i` or
    /// the user enters the menu.
    pub selected_decode_idx: Option<u8>,
    /// True between the operator's BtnA sync-mark press and the
    /// first coarse_sync emit that proves the new slot was captured.
    /// Display loop uses this to flash "SYNC SET — wait next slot"
    /// in the TX strip so the user gets instant feedback instead of
    /// silently mashing BtnA waiting for a state change.
    pub sync_mark_pending: bool,
    /// Most-recent slot index that decode_pipeline finished processing.
    /// decoded_list compares row.slot_seq against this for the "GREEN
    /// = current slot" highlight — using the max slot_seq of visible
    /// rows alone marks ALL retained rows green when no new decodes
    /// arrive for a while (user-observed 2026-05-17 bug: "毎回すべて
    /// 緑、audio 止めても緑"). With this watermark, rows whose
    /// slot_seq is older than `latest_slot_seq` drop back to white.
    pub latest_slot_seq: u32,
    /// Bumped when any menu / operation field above changes so the
    /// display loop repaints the overlay even when WF / decode aren't
    /// updating.
    menu_seq: AtomicU32,
}

/// Required by `clippy::new_without_default`, which this file only
/// started seeing once `hosttest/mfsk-app-shared` pulled it into the
/// workspace (2026-09-20). Cannot replace [`UiState::new`]: that one
/// is `const` because the boards build a `static` from it, and
/// `Default::default` cannot be.
impl Default for UiState {
    fn default() -> Self {
        Self::new()
    }
}

impl UiState {
    pub const fn new() -> Self {
        Self {
            decoded: heapless::Vec::new(),
            heard_at: heapless::Vec::new(),
            slot_period: None,
            published: 0,
            decoded_seq: 0,
            waterfall: heapless::Deque::new(),
            wf_slot_start: heapless::Deque::new(),
            status: StatusInfo {
                mode: None,
                rig_freq_hz: None,
                rig_mode: None,
                utc_sod: None,
                free_heap_kb: 0,
            },
            acq_line: String::new(),
            tx_line: String::new(),
            tx_seq: AtomicU32::new(0),
            dirty_seq: AtomicU32::new(0),
            wf_push_seq: AtomicU32::new(0),
            menu_visible: false,
            menu_selected: 0,
            current_band_idx: 4, // 20m default
            current_df_hz: 0,
            auto_cq_enabled: false,
            demo_mode_enabled: false,
            selected_decode_idx: None,
            sync_mark_pending: false,
            latest_slot_seq: 0,
            menu_seq: AtomicU32::new(0),
        }
    }

    /// Bump the menu_seq watermark so the display loop knows to
    /// repaint the overlay. Call from menu setters / toggles.
    pub fn bump_menu(&self) {
        self.menu_seq.fetch_add(1, Ordering::AcqRel);
        self.bump();
    }

    /// Toggle the Qso-mode demo flag. Returns the new value so the
    /// caller can log / branch on it without re-locking. Bumps the
    /// menu watermark so the button-strip + title row repaint with
    /// the DEMO indicator.
    pub fn toggle_demo_mode(&mut self) -> bool {
        self.demo_mode_enabled = !self.demo_mode_enabled;
        self.bump_menu();
        self.demo_mode_enabled
    }

    pub fn menu_seq(&self) -> u32 {
        self.menu_seq.load(Ordering::Acquire)
    }

    /// Advance the decoded-list cursor. Wraps `[0, decoded_len)` so
    /// the user can cycle through the visible rows. No-op when the
    /// list is empty.
    pub fn cycle_decode_cursor(&mut self) {
        if self.decoded.is_empty() {
            self.selected_decode_idx = None;
            self.bump_menu();
            return;
        }
        let len = self.decoded.len() as u8;
        self.selected_decode_idx = Some(match self.selected_decode_idx {
            None => 0,
            Some(i) if i + 1 >= len => 0,
            Some(i) => i + 1,
        });
        self.bump_menu();
    }

    /// Return the message text of the currently-selected decode row,
    /// or None if no cursor / out-of-range. Used by display.rs to
    /// call `qso::call_station` after parsing the DX callsign out.
    pub fn selected_decode_msg(&self) -> Option<&str> {
        let i = self.selected_decode_idx? as usize;
        // decoded ring is newest-LAST; cursor 0 = newest.
        let len = self.decoded.len();
        if i >= len {
            return None;
        }
        let actual = len - 1 - i;
        self.decoded.get(actual).map(|r| r.msg.as_str())
    }

    /// Clear the decoded-list cursor (e.g. when the menu opens or a
    /// QSO is initiated). Bumps `menu_seq` so the render path drops
    /// the highlight glyph.
    pub fn clear_decode_cursor(&mut self) {
        if self.selected_decode_idx.is_some() {
            self.selected_decode_idx = None;
            self.bump_menu();
        }
    }

    /// Publish one slot's decodes to the station list — **the one way
    /// every receiver fills it**.
    ///
    /// Moves the "latest slot" watermark whether or not anything
    /// decoded (a slot with no decode adds no row, so the list cannot
    /// derive it — and without it the previous slot's stations stay
    /// marked as new), then adds a row per decode through
    /// [`Self::push_decode`]. The conversion from decoder units to the
    /// row's — rounding, clamping, the 22-character cut, a missing SNR
    /// — is here once, where each receiver used to repeat it; FT4, WSPR
    /// and FST4 also never moved the watermark, so their new stations
    /// were never highlighted as such.
    pub fn publish_slot<'a>(&mut self, decodes: impl IntoIterator<Item = SlotDecode<'a>>) {
        self.published = self.published.wrapping_add(1);
        let slot_seq = self.published;
        self.latest_slot_seq = slot_seq;
        for d in decodes {
            self.push_slot_decode(slot_seq, d, false);
        }
        self.bump();
    }

    /// Decodes that arrive **after** their slot was published (the late path's, after the subtraction passes): rows of the latest slot, **without moving the watermark** — the slot is the
    /// same one, so its earlier rows keep their highlight.
    pub fn publish_late<'a>(&mut self, decodes: impl IntoIterator<Item = SlotDecode<'a>>) {
        let slot_seq = self.latest_slot_seq;
        for d in decodes {
            self.push_slot_decode(slot_seq, d, true);
        }
        self.bump();
    }

    /// One decode as a row of slot `slot_seq`; `late`: it came after the slot was published.
    fn push_slot_decode(&mut self, slot_seq: u32, d: SlotDecode<'_>, late: bool) {
        let mut msg: String<22> = String::new();
        // By characters, not bytes: a cut inside a multi-byte
        // character would not be a `str`.
        for ch in d.text.chars() {
            if msg.push(ch).is_err() {
                break;
            }
        }
        self.push_decode(DecodedRow {
            df_hz: d.freq_hz.round().clamp(0.0, 65_535.0) as u16,
            snr_db: if d.snr_db.is_finite() {
                d.snr_db.round().clamp(-128.0, 127.0) as i8
            } else {
                0
            },
            hard_errors: d.hard_errors.min(255) as u8,
            dt_ds: (d.dt_sec * 10.0).round().clamp(-99.0, 99.0) as i8,
            msg,
            slot_seq,
            first_seq: slot_seq,
            late,
        });
    }

    /// Push a fresh decode. Dedupes by `msg` — if the message text
    /// already lives in the ring, the existing entry is removed and
    /// the new copy appended at the back, preserving its original
    /// `first_seq` (so a recurring callsign doesn't re-trigger the
    /// "new" highlight). When the message is genuinely new, append
    /// and stamp `first_seq = slot_seq`. Drops the front when full.
    pub fn push_decode(&mut self, mut row: DecodedRow) {
        // `heard_at` is only ever changed here, in step with `decoded`;
        // a board that never stamped it starts with it empty, so bring
        // it level first.
        while self.heard_at.len() < self.decoded.len() {
            let _ = self.heard_at.push(std::time::Instant::now());
        }
        if let Some(idx) = self.decoded.iter().position(|r| r.msg == row.msg) {
            // Carry forward the first-seen seq from the existing
            // entry — its highlight semantics belong to *that* slot,
            // not this re-detection.
            row.first_seq = self.decoded[idx].first_seq;
            self.decoded.remove(idx);
            self.heard_at.remove(idx);
        } else if self.decoded.is_full() {
            self.decoded.remove(0);
            self.heard_at.remove(0);
        }
        // `push` only fails on saturation; the branches above ensure
        // there's room.
        let _ = self.decoded.push(row);
        let _ = self.heard_at.push(std::time::Instant::now());
        self.decoded_seq = self.decoded_seq.wrapping_add(1);
        self.bump();
    }

    /// Rows pushed in all; see the field.
    pub fn decoded_seq(&self) -> u32 {
        self.decoded_seq
    }

    /// Set the slot period "heard this slot" is measured against — once,
    /// at boot, from the mode.
    pub fn set_slot_period_ms(&mut self, ms: u32) {
        self.slot_period = Some(core::time::Duration::from_millis(ms as u64));
    }

    /// Every row, oldest first, with whether it counts as **heard this
    /// slot**: last heard less than one slot period ago.
    ///
    /// **The display's rule, not the receiver's.** This used to be a
    /// watermark each receiver had to move every slot
    /// (`latest_slot_seq`), including slots that decoded nothing — and
    /// FT4, WSPR and FST4 never moved it. Measured from the row's own
    /// time instead, a slot that decodes nothing turns the last one's
    /// stations white by itself, and a receiver only has to report
    /// decodes. `false` for every row when no period was set.
    pub fn decoded_current_iter(&self) -> impl Iterator<Item = (&DecodedRow, bool)> {
        let now = std::time::Instant::now();
        let period = self.slot_period;
        self.decoded.iter().enumerate().map(move |(i, r)| {
            let current = match (period, self.heard_at.get(i)) {
                (Some(p), Some(t)) => now.duration_since(*t) < p,
                _ => false,
            };
            (r, current)
        })
    }

    /// Push one fresh waterfall row (= one stage1_inc pair's
    /// decimated spectrum). Drops the oldest row when full and bumps
    /// `wf_push_seq` so the display loop's fingerprint check fires
    /// even after the ring saturates at `WF_DEPTH`.
    pub fn push_waterfall(&mut self, row: WfLine) {
        self.push_waterfall_at(row, u8::MAX);
    }

    /// [`Self::push_waterfall`] with the row's position in its slot.
    ///
    /// **`pair_idx` is `stage1_inc`'s `j_b`** — the *odd* row of the
    /// pair it just computed (`j_b = 2j + 1`), not the pair number. So
    /// the first tick of a slot carries 1 and **0 never appears**; a
    /// `== 0` test here drew no rule at all, which is how this shipped
    /// once. `u8::MAX` means "not stated", which is what the plain
    /// `push_waterfall` passes.
    ///
    /// The renderer rules the marked row, so the operator can see the
    /// grid the decoder is actually using against the transmissions on
    /// the band.
    pub fn push_waterfall_at(&mut self, row: WfLine, pair_idx: u8) {
        if self.waterfall.is_full() {
            let _ = self.waterfall.pop_front();
            let _ = self.wf_slot_start.pop_front();
        }
        let _ = self.waterfall.push_back(row);
        let _ = self.wf_slot_start.push_back(pair_idx <= 1);
        self.wf_push_seq.fetch_add(1, Ordering::AcqRel);
        self.bump();
    }

    /// Slot-start flags, parallel to [`Self::waterfall_iter`].
    pub fn waterfall_marks_iter(&self) -> impl Iterator<Item = &bool> {
        self.wf_slot_start.iter()
    }

    /// Monotonic count of `push_waterfall` calls. Display loop uses
    /// this to detect new WF rows after the ring saturates at
    /// `WF_DEPTH`; a `len()` comparison alone plateaus at full ring.
    pub fn wf_push_seq(&self) -> u32 {
        self.wf_push_seq.load(Ordering::Acquire)
    }

    /// Newest-last view of all retained rows. Vec → slice iter.
    pub fn decoded_iter(&self) -> impl Iterator<Item = &DecodedRow> {
        self.decoded.as_slice().iter()
    }

    pub fn decoded_len(&self) -> usize {
        self.decoded.len()
    }

    /// Waterfall iterator — oldest first, newest last.
    pub fn waterfall_iter(&self) -> impl Iterator<Item = &WfLine> {
        self.waterfall.iter()
    }

    pub fn waterfall_len(&self) -> usize {
        self.waterfall.len()
    }

    /// Render-side dirty check. Returns the current dirty seq;
    /// readers should compare with their last-seen value and skip the
    /// LCD push when equal.
    pub fn dirty_seq(&self) -> u32 {
        self.dirty_seq.load(Ordering::Acquire)
    }

    fn bump(&self) {
        self.dirty_seq.fetch_add(1, Ordering::AcqRel);
    }

    /// Update status bar from any thread.
    pub fn update_status(&mut self, f: impl FnOnce(&mut StatusInfo)) {
        f(&mut self.status);
        self.bump();
    }

    /// Replace the TX-line text. Truncates silently if `s` overflows
    /// 48 chars (the strip is ~22 cols at 6-px font width).
    pub fn set_tx_line(&mut self, s: &str) {
        self.tx_line.clear();
        for ch in s.chars() {
            if self.tx_line.push(ch).is_err() {
                break;
            }
        }
        self.tx_seq.fetch_add(1, Ordering::AcqRel);
        self.bump();
    }

    pub fn tx_line(&self) -> &str {
        self.tx_line.as_str()
    }

    /// Set (or, with an empty string, clear) the acquisition line.
    /// Bumps the same sequence the TX strip redraws on, since that is
    /// where it is shown.
    pub fn set_acq_line(&mut self, s: &str) {
        if self.acq_line.as_str() == s {
            return;
        }
        self.acq_line.clear();
        for ch in s.chars() {
            if self.acq_line.push(ch).is_err() {
                break;
            }
        }
        self.tx_seq.fetch_add(1, Ordering::AcqRel);
        self.bump();
    }

    pub fn acq_line(&self) -> &str {
        self.acq_line.as_str()
    }

    pub fn tx_seq(&self) -> u32 {
        self.tx_seq.load(Ordering::Acquire)
    }
}

/// Process-wide single instance. `Mutex` not `RwLock` since both
/// sides hold the lock briefly and esp-idf's `RwLock` has no async
/// advantages here.
pub static UI: Mutex<UiState> = Mutex::new(UiState::new());
