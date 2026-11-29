//! Decoded message list. Seven 16 px rows at y ∈ [114, 226) by
//! default; [`render_in`] takes the region explicitly, which is how the
//! CoreS3 gives it the full height of its 320 px canvas. Newest decode
//! at the top; older rows scroll down as new decodes land.
//!
//! Each row is `"-NN ffff  message ..."` at FONT_6X10 (22 chars max,
//! fits 135 px width with 3 px slack). Borderline decodes
//! (`hard_errors ≥ 24`) get a trailing `!` plus amber tint so users
//! can spot CRC-luck candidates without reading the error column.
//! Cursor / "Call this station" wiring is deferred to Phase 6 (button
//! integration); for Phase 3 this is read-only.

use core::fmt::Write as _;

use embedded_graphics::{
    mono_font::{MonoTextStyleBuilder, ascii::FONT_6X10},
    pixelcolor::Rgb565,
    prelude::*,
    primitives::{PrimitiveStyle, Rectangle},
    text::{Baseline, Text},
};
use heapless::String;

use crate::ui::state::DecodedRow;

/// Region geometry on the 135 × 240 panel.
pub const ORIGIN_Y: i32 = 114;
pub const HEIGHT: u32 = 112;
pub const ROW_PX: u32 = 16;
/// Visible rows in the default region (HEIGHT / ROW_PX).
pub const ROWS: usize = (HEIGHT / ROW_PX) as usize;
/// Most rows any caller may ask [`render_in`] for. Sizes the scratch
/// `Vec`; the CoreS3 uses 12 of these, the two 240 px-tall panels 7.
pub const MAX_ROWS: usize = 16;
/// FONT_6X10 char width.
pub const CHAR_W: u32 = 6;
/// Max characters a row can hold, at the widest panel this renders
/// on. Callers pass their own width; this only sizes the buffer.
pub const MAX_ROW_CHARS: usize = (crate::ui::state::WF_COLS as u32 / CHAR_W) as usize;
const ROW_CHARS: usize = MAX_ROW_CHARS;

/// One row's text: `dB DT Freq Message`, clipped to the row width.
///
/// **Split out so it can be tested on the host** — this is where the
/// blank-message bug lived, and `render_in` needs a `DrawTarget` that
/// `hosttest/mfsk-app-shared` would otherwise have to fake to reach
/// it. `hosttest` compiles this same file (`#[path]`, never a copy)
/// and pins the case below.
///
/// **The buffer is `ROW_CHARS` wide, and that is not a detail.** It
/// was `String<32>` while `ROW_CHARS` was 40, and the two are used
/// together: the room offered to the message was computed from
/// `ROW_CHARS`, so with a 14-character prefix it offered 25
/// characters into a buffer with 18 left.
/// `heapless::String::push_str` is all-or-nothing — it returns `Err`
/// and writes *nothing* — and a `let _ =` swallowed it, so **every
/// message of 19 characters or more rendered with a blank message
/// column**, its SNR, DT and frequency intact. On a JA morning that
/// is one row in five: `/P` compound calls make
/// `JG3AGB/P JE1NGI PM95`, exactly 20 characters (71 of 380 decodes,
/// 2026-09-20 on 7041 kHz).
pub fn row_text(row: &DecodedRow) -> String<ROW_CHARS> {
    let mut s: String<ROW_CHARS> = String::new();
    let snr = row.snr_db.clamp(-30, 30);
    // **WSJT-X's column order**: dB, DT, Freq, Message. The one it
    // puts first, UTC, is left out — six characters plus a space does
    // not fit beside a 22-character message in `ROW_CHARS` (40), and
    // the status bar already carries the clock.
    //
    // `ROW_CHARS` otherwise has the room: 3 + 4 + 4 + three spaces is
    // 14, so a full-length message still lands with slack.
    let dt = row.dt_ds.clamp(-99, 99) as f32 / 10.0;
    let _ = write!(&mut s, "{snr:>+3} {dt:>+4.1} {:>4} ", row.df_hz);
    // Room comes from the buffer as well as from the row width, so a
    // future change to either cannot silently blank the column again.
    // The `- 1` keeps a gap at the right edge.
    let msg_room = ROW_CHARS
        .min(s.capacity())
        .saturating_sub(s.len())
        .saturating_sub(1);
    let msg = row.msg.as_str();
    let msg_take = msg.len().min(msg_room);
    // Now that the room is real, a failure here would be a bug rather
    // than a long message; `debug_assert` says so without costing the
    // release build.
    let msg_start = s.len();
    let pushed = s.push_str(&msg[..msg_take]);
    debug_assert!(pushed.is_ok(), "row buffer too small for its own width");
    // A decode that came after its slot was published (the late path's) ends in `+`, in the column after the longest message (22 characters), so the marks line up whatever the message.
    if row.late {
        let end = msg_start + LATE_MARK_AFTER;
        if end + 2 <= s.capacity() {
            while s.len() < end {
                let _ = s.push(' ');
            }
            let _ = s.push_str(" +");
        }
    }
    s
}

/// Characters of message the `+` of a late row leaves room for (a message is at most 22).
const LATE_MARK_AFTER: usize = 22;

/// Clear + repaint the decoded list. Idempotent — caller gates by
/// `UiState::dirty_seq`. Rows whose **first** observation lands in
/// the latest visible slot (= genuinely new callsigns this slot)
/// get inverse video (dim cyan bg); recurring callsigns from a
/// `wav_sim` loop draw plain white-on-black, since their `first_seq`
/// stays at the slot they were originally seen.
///
/// Render direction: top of region = **newest** decode (matches
/// WSJT-X / JTDX UX). Older rows scroll downward as new ones arrive.
///
/// Per-row painting only covers the row's vertical band (16 px ×
/// 135 = 2 160 px), and each glyph cell carries `background_color`
/// so no separate wipe is needed — eliminates the 100 ms-cadence
/// flicker the full-region clear was causing.
pub fn render<D>(display: &mut D, rows: &[DecodedRow], width: u32) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    // Compatibility shim: fall back to "max slot_seq among visible
    // rows" (legacy semantic). Newer callers pass an explicit
    // `latest_slot_seq` via `render_with_cursor` so rows go back to
    // white when no new decode arrives.
    render_with_cursor(display, rows, None, None, width)
}

/// Phase 1.7.2: render variant that overlays a cursor on the
/// `selected_idx`-th row (0 = newest). User picks a peer this way
/// and BtnA calls `qso::call_station(dx)` on the highlighted row.
///
/// `latest_slot_seq`: pipeline-side watermark of the most-recent
/// slot processed. When provided, rows with `slot_seq == watermark`
/// render GREEN ("current slot"); older rows render WHITE.
/// When `None`, falls back to "max slot_seq among visible rows".
pub fn render_with_cursor<D>(
    display: &mut D,
    rows: &[DecodedRow],
    selected_idx: Option<u8>,
    latest_slot_seq: Option<u32>,
    // Panel width in pixels. The row buffer is sized for the widest
    // panel; this is how much of it actually gets painted.
    width: u32,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    render_in(
        display,
        rows,
        selected_idx,
        latest_slot_seq,
        width,
        ORIGIN_Y,
        ROWS,
    )
}

/// [`render_with_cursor`] with the region given explicitly.
///
/// The constants above describe a 240 px-tall panel, which is what the
/// M5StickS3 and the Core2 have. The CoreS3 draws the same widgets on
/// a 240x320 canvas, where holding the list to 7 rows leaves 80 px of
/// blank panel below it — the decoded stations are the reason the
/// screen exists, so they get the space.
///
/// `row_count` is clamped to [`MAX_ROWS`].
#[allow(clippy::too_many_arguments)]
pub fn render_in<D>(
    display: &mut D,
    rows: &[DecodedRow],
    selected_idx: Option<u8>,
    latest_slot_seq: Option<u32>,
    width: u32,
    origin_y: i32,
    row_count: usize,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    // GREEN = "appeared in pipeline's CURRENT slot". If caller passes
    // the pipeline watermark, use that — otherwise fall back to the
    // legacy "max slot_seq among visible rows" (which makes every
    // row green when no new decodes arrive).
    let take = rows.len().min(row_count.min(MAX_ROWS));
    let latest_seq = latest_slot_seq.unwrap_or_else(|| {
        rows[rows.len() - take..]
            .iter()
            .map(|r| r.slot_seq)
            .max()
            .unwrap_or(0)
    });
    render_core(
        display,
        rows,
        &|k| rows[k].slot_seq == latest_seq,
        selected_idx,
        width,
        origin_y,
        row_count,
    )
}

/// [`render_in`] with "heard this slot" decided by the caller, one flag
/// per row of `rows` — what `UiState::decoded_current_iter` yields. The
/// CoreS3 panel uses this: the rule is the UI's own (a row heard less
/// than one slot period ago), not a watermark each receiver has to
/// move. A missing flag reads as not current.
#[allow(clippy::too_many_arguments)]
pub fn render_in_flags<D>(
    display: &mut D,
    rows: &[DecodedRow],
    current: &[bool],
    selected_idx: Option<u8>,
    width: u32,
    origin_y: i32,
    row_count: usize,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    render_core(
        display,
        rows,
        &|k| current.get(k).copied().unwrap_or(false),
        selected_idx,
        width,
        origin_y,
        row_count,
    )
}

/// The drawing both rules share. `is_current(k)` is asked about
/// `rows[k]`.
#[allow(clippy::too_many_arguments)]
fn render_core<D>(
    display: &mut D,
    rows: &[DecodedRow],
    is_current: &dyn Fn(usize) -> bool,
    selected_idx: Option<u8>,
    width: u32,
    origin_y: i32,
    row_count: usize,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let row_count = row_count.min(MAX_ROWS);
    // Operator-requested 2026-05-17 final simplification: black bg
    // always (native panel contrast max), distinguish via text color
    // only.
    //   green text  = appeared in CURRENT slot (recent — regardless
    //                 of whether the same callsign appeared earlier)
    //   white text  = carried over from earlier slot (not heard this
    //                 cycle)
    //   orange text = BtnB cursor selection (callable target)
    let bg = Rgb565::BLACK;
    let fg = Rgb565::WHITE;
    let current_fg = Rgb565::GREEN;
    let cur_fg = Rgb565::CSS_ORANGE;

    let n = rows.len();
    let take = n.min(row_count);
    let start = n - take;
    // Trailing `take` entries = most recently updated. Reverse so
    // the most-recently-updated lands at the *top* of the region —
    // carrying each row's index into `rows` for `is_current`.
    let visible: heapless::Vec<(usize, &DecodedRow), MAX_ROWS> = rows[start..]
        .iter()
        .enumerate()
        .rev()
        .take(row_count)
        .map(|(j, r)| (start + j, r))
        .collect();

    for (i, (k, row)) in visible.iter().enumerate() {
        let y = origin_y + (i as i32) * ROW_PX as i32;
        let row_y_text = y + 3; // 3 px top padding inside the row band

        // "Current slot" = the row was last detected in the latest
        // visible slot, even if the same callsign appeared in earlier
        // slots too (operator semantics 2026-05-17: focus is "did I
        // hear this station this cycle?" not "first time ever").
        // Cursor takes visual precedence — it's the actionable row.
        let is_current_slot = is_current(*k);
        let is_selected = selected_idx == Some(i as u8);
        let row_fg = if is_selected {
            cur_fg
        } else if is_current_slot {
            current_fg
        } else {
            fg
        };
        let style = MonoTextStyleBuilder::new()
            .font(&FONT_6X10)
            .text_color(row_fg)
            .background_color(bg)
            .build();

        // Paint the row band black first so the right-margin gap
        // (after the text) is uniformly clean. Tiny single-row wipe
        // (135 × 16 = 2160 px) — well under the flicker threshold.
        // Background is always black now; distinction is text-color
        // only.
        Rectangle::new(Point::new(0, y), Size::new(width, ROW_PX))
            .into_styled(PrimitiveStyle::with_fill(bg))
            .draw(display)?;

        let s = row_text(row);
        // Trailing `!` for hard_errors >= 24 dropped 2026-05-17 —
        // SNR column already conveys decode quality (user request).
        Text::with_baseline(s.as_str(), Point::new(0, row_y_text), style, Baseline::Top)
            .draw(display)?;
    }

    // Blank any rows below the last visible decode (when ring isn't
    // full yet, or a slot dropped older entries off the front).
    let drawn = visible.len();
    if drawn < row_count {
        let blank_y = origin_y + (drawn as i32) * ROW_PX as i32;
        let blank_h = ((row_count - drawn) as u32) * ROW_PX;
        Rectangle::new(Point::new(0, blank_y), Size::new(width, blank_h))
            .into_styled(PrimitiveStyle::with_fill(bg))
            .draw(display)?;
    }

    Ok(())
}
