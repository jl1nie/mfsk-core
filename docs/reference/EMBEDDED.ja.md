# 組込ターゲット

`mfsk-core` は `no_std + alloc` 対応である。FT8 のデコードパス
(`mfsk_core::ft8::decode_block`) は、呼び出し側が FFT バックエンドを
供給すれば実用 RAM ~150 KB のチップでも動作する。FST4・FT4・WSPR も
それぞれ別の経路で実機に到達している。本書は組込インテグレータ向けの
リファレンスで、ライブラリが呼び出し側に要求するもの、必要なスクラッチ、
そして我々が実際に動かしているターゲットで期待できる性能を扱う。

## 目的別の入口

- **新しい MCU に `mfsk-core` を載せたい** →
  [FFT extern Rust 契約](#fft-extern-rust-契約)、次に
  [組込利用向け Cargo feature](#組込利用向け-cargo-feature)。
  [`embedded-poc/embedded-shared/src/esp_dsp_fft.rs`](https://github.com/jl1nie/mfsk-core/blob/main/embedded-poc/embedded-shared/src/esp_dsp_fft.rs)
  が写して使える実例。
- **C から、あるいは非 Rust の ESP-IDF プロジェクトから呼びたい** →
  [C / 非 Rust プロジェクトからの呼び出し](#c--非-rust-プロジェクトからの呼び出し)、
  ABI そのものは [`BINDINGS.md`](BINDINGS.ja.md)。
- **既存のコントローラを運用したい** →
  [`MANUAL_M5STACK_CORES3.md`](MANUAL_M5STACK_CORES3.ja.md)（CoreS3、
  USB 経由で無線機から音声を取る）または
  [`MANUAL_M5STICKS3.md`](MANUAL_M5STICKS3.ja.md)（StickS3 デモ機）。
- **組込アプリに手を入れたい** →
  [`embedded-poc/CLAUDE.md`](https://github.com/jl1nie/mfsk-core/blob/main/embedded-poc/CLAUDE.md)
  のボード横断ツールチェーン注記と LX6/LX7 比較表、次に各クレートの
  `CLAUDE.md`。
- **FT8 ではなく WSPR** → [WSPR on embedded](#wspr-on-embedded)。
- **ロードマップを追いたい** → [`ROADMAP.md`](../notes/ROADMAP.md) の
  Phase B-Stick（StickS3 デモ / 音響フォールバック）、Phase B-Core
  （CoreS3 メイン UAC コントローラ）、Phase E（WSPR）。
- **ホスト専用の利用** → [`LIBRARY.md`](LIBRARY.ja.md)。

## 目次

- [アーキテクチャ: f32 と固定小数点が 1 つのコードベースを共有する仕組み](#アーキテクチャ-f32-と固定小数点が-1-つのコードベースを共有する仕組み)
- [テスト対象](#テスト対象)
- [組込利用向け Cargo feature](#組込利用向け-cargo-feature)
- [FFT extern Rust 契約](#fft-extern-rust-契約)
- [per-symbol DFT: Goertzel](#per-symbol-dft-goertzel)
- [Q-format クイックリファレンス](#q-format-クイックリファレンス)
- [C / 非 Rust プロジェクトからの呼び出し](#c--非-rust-プロジェクトからの呼び出し)
- [出荷していないもの](#出荷していないもの)
- [性能ベンチマーク](#性能ベンチマーク)
- [Streaming RX pipeline アーキテクチャ](#streaming-rx-pipeline-アーキテクチャ)
- [バイナリフットプリント](#バイナリフットプリント-core2-リファレンスxtensa-esp32-elf-size--a)
- [後から読み込むアプリ: 小さな窓に入る 1 つのリロケータブルなイメージ](#後から読み込むアプリ-小さな窓に入る-1-つのリロケータブルなイメージ)
- [プロトコル別の組込ステータス](#プロトコル別の組込ステータス)
- [WSPR on embedded](#wspr-on-embedded)

## アーキテクチャ: f32 と固定小数点が 1 つのコードベースを共有する仕組み

DSP / FEC パイプライン全体は **scalar trait** でパラメータ化されて
おり、同じソースが host 側 f32 パスと組込側整数パスのいずれにも
**コード重複なし** で compile される:

- [`engine::scalar::SpecScalar`] — spectrogram / DFT 出力 scalar
  (host は `f32`、embedded cs 格納は `Q14i16`)。
- [`engine::scalar::LlrScalar`] — wide-accumulator 付き LLR scalar。
  host は `f32`、`fixed-point-llr` 下では **`Q11i16` + i32 wide
  accumulator**。[^llrwidth]
- [`engine::scalar::Cmplx<S>`] — `SpecScalar` 上のジェネリック複素数。
  0.6.3 (cleanup β.5) 以降は `num_complex::Complex<S>` の type
  alias、組込整数パスと host f32 パスで同じ複素演算実装を共有。
- `compute_llr_generic<P, S, T>`、`compute_snr_db_generic<P, S>`、
  `bp_decode_generic_nms<P, T>` — すべて scalar 型をジェネリック
  パラメータとして取り、`(P, S, T)` の組ごとに 1 monomorphisation。

`fixed-point` Cargo feature は **プロトコル glue がどの scalar 型を
拾うかを切り替えるだけ** — generic 本体は不変。組込ポートと host
ビルドは 99 % のコードを共有しており、バグ修正と最適化は一度の作業
で両方に適用される。

[^llrwidth]: なぜ Q11i16 で、それより狭くないのか。LLR 型は 0.5.x まで
    `Q3i8` で、0.6.2 が拡げた。`qso3_busy.wav` に対し、host fixed-point
    + rustfft は f32 なら 16/18 取れたが `Q3i8` では **9/18** まで落ち、
    その ~0.875 の量子化ステップが recall 天井を決めていた — DSP 側では
    ない。`Q11i16`（~1/2048 LSB）は host ではその差を完全に埋める。実機
    では上乗せは1件（6/18 → 7）で、残る host との差は NSTEP-half・
    coarse-sync の簡略化・`fine_refine_pass1` 不在による（CoreS3 の
    per-slot パイプラインには現在その代替がある — [CoreS3 の per-slot
    デコード](#cores3-の-per-slot-デコード-fine-sync再試行key-up-基準の打ち切り)参照）。BP scratch は
    ~6 KB から ~12 KB に倍増するが、S3 / Core2 の内蔵 DRAM 予算内に
    収まる。`Q3i8` 型は比較経路用に `engine::scalar` に残置。（上記の
    sweep は 0.6.3 の OSD tightening 以前の計測で、その後 f32 host
    recall は CRC-luck phantom 3 件分下がって 16/18 → 13/18 になった。）

### fixed-point スイッチが現在配線されている範囲

| Component | Generic over | Fixed-point switch 配線済み? |
|---|---|---|
| LDPC BP NMS (`fec::ldpc::bp`) | `LlrScalar` | ✅ **`fixed-point-llr`** 経由 — #349 以降は独立した opt-in feature。LX7 では i16 ループは f32 の 0.85 倍（＝遅い） |
| LLR 計算 (`engine::llr`) | `SpecScalar` × `LlrScalar` | ✅ `fixed-point`（スペクトル）× `fixed-point-llr`（LLR 型） |
| BP scratch pool (`BpScratch<P, T>`) | `LdpcParams` × `LlrScalar` | ✅ — FT8 LDPC(174,91) と FST4/uvpacket LDPC(240,101) で機能 |
| FT8 spectrogram + DFT (`ft8::decode_block`) | `SpecScalar` × `AudioSample` | ✅ `old-s3-flow` 経由 |
| WSPR (`wspr::decode`, `wspr::ddc`) | — | ❌ — 組込でも host と同じ plain f32 を `fft-extern` 経由で実行。整数パスを一度も必要としていない。下記 [WSPR on embedded](#wspr-on-embedded) 参照 |
| **FT4** | (host f32 のみ) | ❌ — かつ必要が無い。FT4 は FST4 と同じく generic な `engine::pipeline` を通るので `fixed-point` はこの経路では no-op であり、そもそも LX7 では f32 より遅いと実測されている (issue #198)。**実機でビルドしデコードするところまで到達済み** — [プロトコル別の組込ステータス](#プロトコル別の組込ステータス) 参照 |
| **Q65 / JT9 / JT65** | (host f32 のみ) | ❌ — #390 以降 `alloc,<mode>,fft-extern` でビルドは通るが、組込側から駆動するものがまだ無い（固定小数点パスもアプリも未着手） |
| **JTTY** | (host f32 のみ) | ❌ — host のみ。#477 の P6（組込）は未決定 |

つまり: **trait 基盤は protocol 非依存だが、組込ビルドで実際に整数
パスに切り替わるプロトコルは FT8 のみ。**

WSJT-X 3.2 で host のデコード API に加わった 2 つは、組込パスには届かない:
FT8 の a7（`Ft8Extras::a7`、リストデコーダ。デコーダが保持する直前スロットのデコードを入力に
とる。`ft8::decode` だけが持ち、`ft8::decode_block` 以下には読む箇所が無い）
と、FST4 のノイズブランカ（`Fst4Extras::noise_blanker`、既定はオフ）。
組込アプリはどちらも設定しない。

**整数パスに切り替わることは「チップ上で動く」の定義ではない。**
generic な `engine::pipeline` そのものが組込経路であり、FST4 は
`decode_block` を移植せずに実機へ到達した（issue #306）。FT4 も同じ道を
通った。`decode_block` が存在するのは FT8 自身の downsample chain が
192 000 点 FFT を要求するからで、特定の FFT を回避する手段であって
組込可能性の定義ではない。[プロトコル別の組込ステータス](#プロトコル別の組込ステータス)
を参照。

WSPR は全く別経路で組込に到達した（詳細は後述）。上の表だけ見ると
「FT8 しかチップ上で動かない」と読めてしまうのでここで一言添えておく
——`decode_block` のスペクトログラム/DFT 機構も整数パイプラインも
不要で、理由は S3 の dual-core の余裕が WSPR のずっと遅いケイデンス
（120 秒スロット vs FT8 の post-SlotEnd ~1.2 秒目標）を plain f32
のままで十分吸収するから。

## テスト対象

| Target | MCU | Backend | Status |
|---|---|---|---|
| **M5StickS3** | **ESP32-S3 (Xtensa LX7 dual-core, 240 MHz, 8 MB Octal PSRAM, ES8311 codec, ST7789P3 135×240 LCD, KEY1/KEY2)** | esp-dsp `_ae32_` asm (LX6/LX7 共通、scalar single-issue) — LX7 PIE `_aes3_` への移行は保留中、[`PHASE_D_PIE_SIMD.md`](../notes/PHASE_D_PIE_SIMD.md) 参照 | **デモ / 音響 fallback コントローラ** (2026-05-17 pivot — このボードは USB host 用の VBUS を供給できない。S3 のシリコンは host 可だが、基板が電源経路を配線していない) — `embedded-poc/m5stack-s3-app/` (LCD UI + QSO FSM + BLE CI-V + 音響 mic + WiFi UDP log)。 |
| **M5Stack Core2** | **ESP32-D0WD-V3** (Xtensa LX6, dual-core 240 MHz, single-issue f32 FPU, 16 MB flash, ~4 MB PSRAM) — `espflash board-info` 確認: `Chip type: esp32 (revision v3.1)` / `Features: WiFi, BT, Dual Core, 240MHz`。ESP32-S2 (LX7、single-core、BT 無し) や S3 では **ない**。 | esp-dsp ASM (`dsps_dotprod_s16_ae32`、`dsps_fft2r_*`) | **本番アプリ (`wav_sim` 専用)** — `embedded-poc/m5stack-core2-app/` が baked `wav_sim` 音源ループに対し同じ `decode_block` を LX6 上で走らせて `mfsk-app-shared` API を交差検証する役割。古典 ESP32 には USB peripheral が無いので mic / speaker / USB-Host 経路はこのボードでは扱わない — Core2 は共有 QSO FSM の LX6 second-board verifier。(独立した Core2 コンピュート bench `embedded-poc/m5stack-core2/` は #61 Phase 3 で retired、wav_sim 経路はこの app crate に統合済み。) |
| ESP32-S3 compute bench | Xtensa LX7 | esp-dsp ASM | **タイミング回帰 bench** — `embedded-poc/m5stack-s3/`、缶詰 WAV 入力に対し `decode_block` を走らせ per-stage timing sweep。エンドユーザ向けではない。 |
| **M5Stack CoreS3** | ESP32-S3 LX7 + AXP2101 PMIC + AW9523B I/O expander (USB host の VBUS には port1 bit7 `BOOST_EN` + port0 bit5 `USB_OTG_EN` + port0 bit1 `BUS_OUT_EN` の**3つすべて**が必要 — `embedded-poc/CLAUDE.md` の "USB host VBUS on CoreS3" 参照) | esp-dsp `_ae32_` asm (同じ Phase D D1 移行が適用される) | **本命の UAC コントローラ ターゲット** (Phase B-Core、2026-05-17 pivot) — `embedded-poc/m5stack-cores3-app/`。Phase 0-Core (bringup) + Phase 1-Core (AW9523B BUS_OUT_EN + UAC host) は commit `1a93c92` で出荷済み。M5StickS3 は USB-OTG host 用の VBUS を供給できない（シリコンは host 可、基板に VBUS 源回路が無い — issue #360 参照）ため **デモ / 音響 fallback** ボードに再定義され、IC-705 への実際の USB Audio Class 経路は代わりに CoreS3 に載る。`docs/notes/ROADMAP.md` Phase B-Core 参照。 |

### その他のターゲット — 検証済 vs 願望

`fft-extern` 契約はターゲット移植可能になるよう **設計** されており、
`no_std` の feature セットは複数の非 Xtensa MCU に cross-build できる:

| Target | ビルド | FFT shim 提供 | HW テスト済 |
|---|---|---|---|
| `xtensa-esp32-espidf` | ✅ | ✅ esp-dsp (Core2) | ✅ qso1/2/3 sweep |
| `xtensa-esp32s3-espidf` | ✅ | ✅ esp-dsp (S3 bench + S3-app + CoreS3-app) | ✅ 実機オンエア |
| `thumbv8m.main-none-eabihf` (RP2350 Cortex-M33) | ✅ [^xbuild] | ❌ 候補: pico-sdk-rs 経由 CMSIS-DSP | ❌ |
| `riscv32imac-unknown-none-elf` (RP2350 Hazard3) | ✅ [^xbuild] | ❌ DSP ライブラリ無し、FFT は `microfft` | ❌ |
| `thumbv7em-none-eabihf` (Cortex-M4F / M7) | 未試行 | ❌ 候補: CMSIS-DSP `arm_*_q15` | ❌ |
| `thumbv6m-none-eabi` (Cortex-M0+ / RP2040) | 未試行 | ❌ scalar Rust のみ (DSP unit 無し) | ❌ |

[^xbuild]: RP2350 の2行は退役した `mfsk-ffi-ft8` に対して検証したもので、
    0.11.0 でそれが削除されて以降**再確認していない**。現在ビルドされる
    のは `mfsk-core` 自身であり、この feature セットは
    CI の feature matrix（`scripts/feature-matrix.txt` の `alloc ft8 fft-extern` と
    `alloc ft8 fft-extern fixed-point`）が push のたびに検査している —
    ただし RP2350 ターゲットではない。この2つの ✅ は現在の実測ではなく
    「動くはず」と読むこと。

**ESP32 / ESP32-S3** (Xtensa LX6 / LX7) のみが実音源で end-to-end
回しているターゲット。それ以外については:

```sh
cargo build -p mfsk-core --release --no-default-features \
    --features alloc,ft8,fft-extern,fixed-point --target <T>
```

とし、FFT extern Rust シンボルは自前で供給する必要がある。具体的な
RP2040 / RP2350 / Cortex-M shim は将来作業として追跡。

`embedded-poc/embedded-shared/src/esp_dsp_fft.rs` がコピー元の
worked example。

## 組込利用向け Cargo feature

デフォルトは `std`、`parallel`、`fft-rustfft` を含む — これらを切って
組込ベースラインを選ぶ:

```toml
[dependencies]
mfsk-core = { version = "0.17", default-features = false, features = [
    "alloc",            # Vec / Box / String — decode 必須
    "ft8",              # FT8 protocol glue
    "fft-extern",       # 呼び出し側が FFT バックエンドを供給
    "fixed-point",      # u16 spec + i16 DFT（LLR/BP は #349 以降 f32。
                        # i16 の LLR/BP が要るなら "fixed-point-llr" を追加）
    # オプション:
    # "profile-coarse", # stage-2 sub-stage timing 常時出力
] }
```

**`old-s3-flow` は `nstep-half` を含意する** (2026-12-01 までは `fixed-point`。0.6.4 以降):
組込ビルドは NSTEP = NSPS/2 = 960 サンプル/spectrogram カラム、
host デフォルトは WSJT-X 忠実な NSPS/4 = 480。実運用では 2 つの
feature は常に同時に有効化されてきており、結合することで host
fixed-point ビルドが組込時間グリッドを忠実にシミュレートする。

Stage-3 感度は Cargo feature ではなく
`process_candidates_into` の runtime パラメータ (`q_thresh: u32`)。
[`mfsk_core::ft8::decode_block::DEFAULT_Q_THRESH`] は 12 — 現在
出荷しているすべてのターゲットで full recall。下げ (q=6) ると
探索を広げるが wall-clock cost が増える、上げ (q=14) るとターゲット
あたり弱い decode を 1 件落とすかわりに `qso3_busy` で 0–78 ms
節約。本番では `q_thresh` はデフォルトのまま。

Feature リファレンス:

| Feature | 変える内容 | 用途 |
|---|---|---|
| `std` | `std::env`、`std::time::Instant` を取り込む。rustfft からは分離。 | std がある esp-idf-svc 系ターゲット。bare-metal では任意。 |
| `alloc` | `extern crate alloc` + Vec / Box。 | 全 decode パス。 |
| `fft-extern` | `mfsk_core_make_default_fft_planner` extern fn (i16 用 `_planner_16` も) 経由の FFT バックエンド。FFT ライブラリを持たないターゲットは、mfsk-core 自身の `engine::fft::BuiltinPlanner` / `BuiltinPlanner16`（pure Rust。cells flow の長さだけ。忠実パイプラインの FT8 ダウンサンプル、WSPR、MSK144、JT9 の長さでは panic する）を返せる。動かすフローが 1 つなら、その `Plan768Sc16` / `Plan2560Sc16` だけを返してもよい。 | 任意の組込ターゲット。 |
| `fft-rustfft` | rustfft を FFT バックエンドに。 | Host 専用。 |
| `fixed-point` | cells flow(= `cells-flow` + `cells-ap`。後者は FT8 の QSO 文脈の AP の段。AP を使わないイメージは `cells-flow` だけを指定し、armv7a で 2.5 KB 小さい): FT8 は 8 kHz、FT4 は 12 kHz か 8 kHz (`Ft4Rate`) で、半 dB のセルから。**加法的**(2026-12-01)。以前は組込の整数パイプラインで、それは今は `old-s3-flow`。Q11i16 の LLR/BP ホットループは含意**しない**(`fixed-point-llr`、#349 以降オプトイン)。 | 任意の組込ターゲット。faithful と並べて cells flow を使いたいアプリケーション。 |
| `old-s3-flow` | **非推奨。** 旧 S3 フロー: u16 spectrogram + i16 内部 DFT、スライディング和。8 kHz では、公開の 8 kHz エントリーの窓と探索も別になる。`nstep-half` と `cells-flow` を含意。**加法的ではない**。 | ボード(StickS3、Core2、CoreS3)。`fixed-point` と並べて指定。 |
| `nstep-half` | spectrogram カラムレートを NSTEP = NSPS/2 (WSJT-X 忠実な NSPS/4 でなく)。 | `old-s3-flow` で自動有効。host ビルドで組込パスを明示的に simulate する場合以外は、単独で有効にしない。 |
| `parallel` | Rayon 並列 candidate 処理。 | Host 専用。組込では常に off (`std::thread` 無し)。 |
| `profile-coarse` | coarse_sync sub-stage timing を常時 stderr 出力。 | 診断専用。 |
| `osd` | `fft-rustfft` のないビルドでの FT8 の OSD フォールバック (ある場合は OSD は常に使える)。ないと `DecodeDepth::osd` は**エラーなしで無視される**: `ft8::decode_block::osd_available()` (`const fn`) をコンパイル時 assert に使う。 | stage 3 で OSD を使いたいボード。**OSD は約 25 KB のスタックを要する** (ELF の静的フレームから: `process_candidates_into_with_cs_scratch_tuned` 9.6 KB、`osd_strategy::try_fallback` 5.2 KB、`osd_npre` 10.3 KB)。CoreS3 の 16 KB の `dsp_worker` と main のスタックを先に上げる必要がある (`S3_GATE_OSD_ABLATION.md`)。 |

## FFT extern Rust 契約

`mfsk_core::engine::fft::FftPlanner` (および i16 パス用
`FftPlanner16`) が decode パスの FFT trait。`fft-extern` 配下では
リンクされたバイナリが 2 つの `extern "Rust"` factory 関数を提供
することを要求する:

<!-- 非コンパイル: `MyEspDspPlanner`/`MyEspDspPlanner16` はダウンストリーム
     バイナリが用意する具体型のプレースホルダーで、この例はライブラリ
     クレート自身では実行できないバイナリ側の弱リンク契約を示す
     ものである — `engine::fft::default_planner` 自身の doc comment
     (この例の短縮版) も同じ理由で `ignore` にしている。 -->

```rust,ignore
#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_make_default_fft_planner()
    -> Box<dyn mfsk_core::engine::fft::FftPlanner>
{
    Box::new(MyEspDspPlanner::new())
}

#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_make_default_fft_planner_16()
    -> Box<dyn mfsk_core::engine::fft::FftPlanner16>
{
    Box::new(MyEspDspPlanner16::new())
}
```

`embedded-poc/embedded-shared/src/esp_dsp_fft.rs` は esp-dsp の
Xtensa ASM カーネル (`dsps_fft2r_fc32_ae32` + i16 用
`dsps_fft2r_sc16_ae32`) にブリッジする実装例。RP2040 / Cortex-M
実装は CMSIS-DSP に同様にブリッジする。

## per-symbol DFT: Goertzel

FT8 per-symbol DFT は `Σ x[n] · exp(-jωn)` を 8 トーン周波数それぞれ
について NSPS = 1920 サンプル全域で評価する。各 candidate の `cs`
matrix で全 (symbol, tone) ペア (79 sym × 8 tone = 632 DFT/candidate、
~15 candidate/slot ⇒ ~9.5k DFT/slot) について。実装は
`mfsk-core/src/ft8/decode_block/fill_symbol_spectra.rs` にある:

### Goertzel — `fill_symbol_spectra_goertzel`

一般化 Goertzel recursion: (sym, tone) ごとに 2-tap IIR、3 個の
f32 状態を持ち、return 時に破棄。**呼び出し側
scratch ゼロ**、内部 DRAM 静的バッファゼロ、extern シンボル要求
ゼロ。0.6.4 以降、組込呼び出し側の唯一のパス。置き換えられた
legacy BASIS (Q15 sin/cos dot-product) fill path は 0.8.0 で
完全に削除された (issue #162)。

性能トリック: ループを **sample-outer / tone-inner** で並べることで
8 個の per-tone recursion (FT8 トーン数分) が FPU パイプラインを通る
独立した 8 本の dependent chain として走る。LLVM が定数境界の
`NTONES = 8` 内側ループを unroll し、Xtensa FPU が per-chain
latency をほぼ全部並列吸収する。結果: stage-3 cost は旧 BASIS asm
dot product と一致 (S3 `qso3_busy.wav` 上 ~1.4 s)、**scratch ゼロ +
旧 BASIS 比 SNR +0.16..+0.63 dB 改善** (f32 Goertzel は Q15 BASIS
より精度が高かった)。

何故 BASIS を引退させたか: 事前計算済 Q15 sin/cos テーブル
(`BASIS_RE` / `BASIS_IM`、各 `NTONES × NSPS = 15 360` i16 entry ≈
30 KB) を ASM dot product が定格 throughput を出すには fast 内部
SRAM (PSRAM ではない) に置く必要があった — 内部 DRAM 30 KB / 軸 × 2 軸 ×
2 core = **120 KB の内部 DRAM** がまさに M5StickS3 Qso モードの
双方向 I2S DMA descriptor が割当てたい量。ボードの空き連続内部
チャンクが両者を満たせず、Qso モード起動が `i2s_alloc_dma_desc:
allocate DMA buffer failed` で失敗した。Goertzel は perf を落とさず
120 KB を解放し、0.8.0 で BASIS コードと `basis_re`/`basis_im`
scratch 引数そのものを削除して仕上げた — 新規統合では scratch の
配置を一切考える必要がない。

## Q-format クイックリファレンス

| Stage | Format | Range | File |
|---|---|---|---|
| Spectrogram cell | u16 (mag²) | `>> FP_SPEC_SHIFT (12)`、0.6.4 以降飽和 | `ft8::decode_block::spectrogram::Spectrogram` |
| Symbol cs | `Cmplx<f32>` (デフォルト) または `Cmplx<Q14i16>` (`fixed-point`) | f32 無制限、Q14 ±2 | `engine::scalar::Cmplx` (`num_complex::Complex` の type alias) |
| LLR | f32 (host、**および #349 以降は組込のデフォルトも**) または **Q11i16** (`fixed-point-llr`、opt-in。型は 0.6.2 以降 Q11i16 — 0.5.x は `Q3i8` で、解像度律速の recall 天井を解消するため拡張) | f32 無制限、Q11i16 ±16 (~1/2048 LSB) (Q3i8 ±16 (~1/8 LSB) は `engine::scalar` に比較経路用として残置) | `engine::scalar::LlrScalar` |
| BP messages | T (LLR と同じ) | — | `fec::ldpc::bp::bp_decode_generic_nms_with_scratch` |

## C / 非 Rust プロジェクトからの呼び出し

**どちらにせよ Rust のシムが要る。** `mfsk-core` の組込 FFT 契約は
`extern "Rust"` シンボル（`mfsk_core_make_default_fft_planner`）であり、
これは `extern "C"` とは別の ABI で、C の翻訳単位からは定義できない。
したがって非 Rust の統合でも最低限 Rust の staticlib を1つリンクする
ことになる。

どのみち Rust を書くのなら、C ABI を経由するより `mfsk-core` を直接
呼ぶ方が単純である。**FT8 専用の組込 C ABI だった `mfsk-ffi-ft8` が
0.11.0 で退役した**のはそのためで、`embedded-poc/` の3ボードはいずれも
`mfsk-core` を直接呼んでいる。推奨する形はこれ:

```text
your-app/                      # esp-idf プロジェクトルート
├── main/main.c                # アプリケーション
├── components/mfsk/
│   ├── CMakeLists.txt         # IMPORTED static-lib コンポーネント
│   └── lib/libyourshim.a      # 下の Rust ビルド成果物
└── shim/                      # Rust staticlib
    ├── Cargo.toml             # mfsk-core に依存
    ├── .cargo/config.toml     # target = xtensa-esp32s3-espidf, panic=abort
    └── src/lib.rs             # 自分で定義する #[no_mangle] extern "C"
                               # エントリポイントと extern "Rust" FFT planner
```

Xtensa ツールチェーンでシムをビルドする:

```sh
source ~/export-esp.sh
RUSTFLAGS="-C panic=abort" cargo build --release \
    --target xtensa-esp32s3-espidf          # または xtensa-esp32-espidf
```

`-C panic=abort` は必須である。Rust の unwinding panic は `std` を
要するため。ESP-IDF プロジェクトでは通常 `.cargo/config.toml` に置く:

```toml
[target.xtensa-esp32s3-espidf]
rustflags = ["-C", "link-arg=-nostartfiles", "-C", "panic=abort"]
```

アーカイブはコンポーネントとして取り込む:

```cmake
idf_component_register(INCLUDE_DIRS "include"
                       REQUIRES espressif__esp-dsp)
add_library(mfsk_rust STATIC IMPORTED)
set_target_properties(mfsk_rust PROPERTIES
    IMPORTED_LOCATION ${CMAKE_CURRENT_LIST_DIR}/lib/libyourshim.a)
target_link_libraries(${COMPONENT_LIB} INTERFACE mfsk_rust)
```

**手書きのエントリポイントではなく完全な C ABI が欲しい場合**、
`mfsk-ffi` はこれらのターゲットでも staticlib としてビルドでき、
全プロトコルを覆う — [`BINDINGS.md`](BINDINGS.ja.md) 参照。ただし
FT8 専用シムより大きく、session/stream の機構も引き込むので、単一
プロトコルの MCU ビルドなら手書きシムの方が普通は小さい。

[`embedded-poc/idf-component/README.md`](https://github.com/jl1nie/mfsk-core/blob/main/embedded-poc/idf-component/README.md)
がこれを詳しく書いている — シムの `Cargo.toml`、CMake コンポーネント、
ビルド手順、そしてリンク方法2種。ビルド可能なスケルトンではなく
ドキュメントである点に注意: かつて同梱していたファイル群は
`mfsk-ffi-ft8` 前提で書かれており、移行されなかった。

### Streaming capture: I2S / USB Audio → 12 kHz

デコードは 12 kHz の1スロット丸ごとを取る。実際の受信機はそれを持って
おらず、コーデックのレートのまま小さな DMA チャンクを寄越す（I2S や
USB Audio Class 1/2 で典型的には 16 / 24 / 48 kHz）。選択肢は2つ:

- **Rust から**は `engine::dsp::resample` で 12 kHz に変換し、リングは
  アプリ側が持つ。`embedded-poc/embedded-shared/src/pipeline.rs` が
  実例で、その構成は[下](#streaming-rx-pipeline-アーキテクチャ)にある。
- **C から**は `mfsk-ffi` の `mfsk_stream_*` 群がまさにこのリングで、
  モード自身のスロット長からサイズが決まり、ライブラリ側は時計を一切
  読まない — [`BINDINGS.md` §2.5](BINDINGS.ja.md#25-ストリーミング取り込み) 参照。
## 出荷していないもの

mfsk-core はデコード / エンコードパイプラインで止まる。以下は
ハードウェアバラつきで汎用インタフェースが役に立たないので
**意図的にスコープ外**:

- 音声キャプチャ (I2S、マイクゲイン、サンプリングレートクロック復元)
- ディスプレイ / UI (TFT、OLED)
- ネットワーキング (Wi-Fi、BLE、MQTT)
- RTOS タスク配線
- 時刻 / クロック同期 (NTP、GPS)
- 永続ストレージ / 設定

`embedded-poc/` の crate 群が 2 つの特定ボード向けに (esp-idf-svc
で) この全部を配線する一例を示す:

- `embedded-poc/m5stack-s3-app/` — M5StickS3 FT8 controller
  (ES8311 音響 mic、IC-705 への BLE CI-V、LCD UI、QSO FSM、
  オプション WiFi UDP log)。デモ / 音響 fallback ボード (2026-05-17 pivot)。
- `embedded-poc/m5stack-core2-app/` — Core2 (LX6) 兄弟、デコーダ
  を LCD 配線した baked `wav_sim` 音源ループに対し走らせる。
  外部 I/O は保留。`mfsk-app-shared` API を LX6 上で交差検証
  するために存在。

いずれも **example** であり、改変なしに fork することを期待した
maintained アプリではない。テンプレートとして参照し、使えるもの
だけコピー。

## 性能ベンチマーク

3 本のオンエア録音を WAV asset として組込 (12 kHz / mono / i16
PCM、各 ≈ 360 KB)、`rx-wavsim` ストリーミング bench がリアルタイム
ペースでキューパイプラインに流し WAV 完了 notify ごとに 1 スロット
ずつデコード。**post-SlotEnd** = SlotEnd notify から「デコード
完了」までの wall-clock — つまりユーザ知覚 RX latency
(stage 2 はオーディオキャプチャの尾部で走り、この予算からは隠れる。
下の「Streaming RX pipeline architecture」参照)。

`q_thresh = 12` (本番デフォルト、full recall)。

`qso3_busy.wav` は **WSJT-X 公式配布 FT8 リファレンス録音**
(`samples/FT8/210703_133430.wav`、混雑 7 局スロット;
`cmp` で 2026-05-04 bit 一致確認)。`qso1` / `qso2` はオンエア
オリジナル録音 — 幅としては有用だが正式リファレンスではない。

下の S3 LX7 数値は 0.6.3 Q11i16 ship sweep の計測値
(`embedded-poc/m5stack-s3/logs/` に 2026-05-09 開発実行として archive
されていたが raw log file は repo に保存されておらず、0.6.2 → 0.6.3
の Q3i8 → Q11i16 移行 phase log
`logs/s3_phaseA..C_q3i8_2026-05-04.log` 等のみ残置)。0.6.4 Goertzel
は同じ wall-clock を保ちつつ同じ decode で +0.16..+0.63 dB SNR を
追加。0.6.5 firmware での再測定が、0.6.3 OSD tightening が embedded
側数値を動かしていないかの確認には適切。

| WAV | S3 LX7 post-SlotEnd | decoded |
|---|---:|---:|
| qso1 (中域)                            | **1.10 s** | 3 |
| qso2 (中域)                            | **1.68 s** | 4 |
| **qso3 busy band (WSJT-X reference)**  | **1.19 s** | **7 / 18 JTDX** |

### WSJT-X リファレンスでの host wide-band との比較

同じ `qso3_busy.wav` で `decode_frame` (host wide-band: rustfft、
`DecodeDepth::FULL`、max_cand=200、OSD-3 fallback) と `decode_block`
(組込相当: 整数パイプライン、max_cand=15、q=12) を side-by-side
で走らせた結果:

| run | callsigns / 18 JTDX truth | wall-clock | hardware |
|---|---:|---:|---|
| host wide-band (`decode_frame DecodeDepth::FULL 200`) | **16 / 18** | ~140 ms | Ryzen デスクトップ |
| host fixed-point (= embedded, `decode_block` 15) | 7 / 18 | ~6 ms | Ryzen デスクトップ |
| **M5StickS3 LX7** (`decode_block`, 実機)  | 7 / 18 | **1.19 s** | post-SlotEnd, 240 MHz dual-core |
| **M5Stack Core2 LX6** (`decode_block`, 実機) | 7 / 18 | ~2.8 s | post-SlotEnd, 240 MHz dual-core |

組込パスが busy band で外す 11 callsign は host wide-band が走る
広い PASS1=200 サーチ + 反復減算 + OSD-3 fallback を要し、組込
予算ではスキップしている。host fixed-point (6 ms) と組込実機
(1.19 s / 2.8 s) の wall-clock 差は素の CPU 比 (Ryzen ~5 GHz × 16
core vs Xtensa 240 MHz × 2 core) — 両者が同一整数パイプライン
を走らせているのでアルゴリズム / パイプラインオーバーヘッドは無い。

組込パスが取りこぼす 11 局はチューニングの怠慢ではない。PASS1 を広げ
OSD を有効化する案は実測のうえ却下されている — 取りこぼす信号は
coarse_sync のランク 100 より下に居て、BP の努力ではなく反復減算を要する
から。そして FT8 のターンアラウンド予算はスロット全体ではなく
post-SlotEnd ~2 秒だから。数値は
[`DESIGN_RATIONALE.md` §9](../notes/DESIGN_RATIONALE.md#9-why-the-embedded-path-doesnt-widen-pass1-or-enable-osd)
にある。

### `qso3_busy.wav` の per-stage 分解

| stage | Core2 LX6 | S3 LX7 | 備考 |
|---|---:|---:|---|
| stage 1 (キャプチャ中インクリメンタル) | 15 s 中の演算 ≈ 1.0 s | 同 | キャプチャ CPU の ~6 % |
| stage 2 `coarse_sync_split_with_allsum` (キャプチャ中) | 0.65 s | 0.16 s | SlotEnd notify latency 下に隠れる |
| pass 2 `pass2_split` (post-SlotEnd) | 0.19 s | 0.12 s | dual-core、head/tail 分割 |
| stage 3 `stage3_split` (post-SlotEnd) | ≈ 2.5 s | 1.06 s | dual-core、**work-stealing** per-cand |

両チップをこのレンジに入れた wall-clock 改善 2 件:

1. **stage 2 がキャプチャの下に隠れる。** `stage1_inc` がペア 92
   を確定した瞬間 (SlotEnd の ≈ 200 ms 前) に `SpecBundle`
   (spec + per-half allsum) を `spec_q` キューに送るので、main は
   `coarse_sync_split_with_allsum` をオーディオキャプチャの尾部
   と並列に走らせる — post-SlotEnd 予算の中ではなく。
2. **stage 3 の work-stealing。** `dual_core::stage3_split` は
   candidate を head / tail に事前分割しない。PRO_CPU と APP_CPU
   が共有 `Vec<Option<RefinedCandidate>>` から
   `AtomicUsize::fetch_add(1)` で次 candidate を取るので、忙しい
   core が反対側に落ちた遅い / 失敗 candidate で stall しない。
   qso3 (15 cand 中 ~半数が失敗し 4 種類の LLR variant 全部走る)
   で per-cand BP wall-clock variance を吸収する。

## マイクロコントローラでのセルの流れのメモリと時間 (2026-12-01 の測定)

PSRAM のない部品で、**window path** と **late path** (`CellsOptions::p0_window()` / `p0_late()`) にかかるコストです。RP2350 (Pico 2: Cortex-M33 が 2 つ、150 MHz、SRAM 520 KB) を **QEMU 上で、ボードなしで測った、命令数とピーク・ヒープであり、時間ではありません**
(`embedded-poc/rp2350-qemu`、実スロット 64 件の `run-slots.sh`。Cortex-M33 の TRM には命令ごとのサイクル表がないので、1 命令あたりのサイクルは不明です)。

* **生産者には、スロットではなくスライディングウィンドウを渡す。** `CellsProducer::advance_window(&window, first)` / `finish_window` / `first_needed()` が必要とするのは、`first_needed()` 以降の音声だけです (8 kHz で行のペアあたり 3 200 サンプル)。window path のピーク・ヒープは、最大 4 800 サンプルのウィンドウで
  **最大 295 KB**、スロットの 240 KB を 172 KB のセルと並べて持つと 514 KB です。`SnrBaselineAccum` は、行が書かれるたびに SNR の基準を足していきます。
* **late path はスロット全体の音声が要ります** (引き算が、それから残差のセルを作るため): 最大 624 KB で、**520 KB に収まりません**。PSRAM のある部品 (Pico Plus 2) なら動かせます。引き算は `ft8dec` の増分のもので、`SicStorage` の上で動きます。
* **64 スロットでの命令数**: window path は中央値 175 M (最悪 208 M)、f32 の内側の FFT カーネル (microfft) で。ライブラリの i16 のカーネルは 12 % 多くなります。late path は中央値 488 M (最悪 532 M)。1 秒あたり 0.12〜0.17 G 命令と仮定すると、信号の終了後の仕事は、スロットの境界までの 1.86 秒のうちの 0.7〜1.3 秒です。
  CMSIS-DSP の `arm_cfft_q15` / `arm_cfft_f32` は、Cortex-M33 で、microfft の f32 カーネルを (命令数で) 上回りませんでした。
* **再現率** (`jt9` v3.3.0-beta6 と ft8_lib の一覧に対する 60 スロット): window path 73.4 % (1 338 件中 982)、late path 87.6 % (1 172)。整数の前段は WSJT-X のものではなく (`sync8` は浮動小数)、f32 の前段でも、4 メッセージ以内で同じです。
* **CoreS3** (Xtensa LX7 が 2 つ、PSRAM あり。繰り返しの `qso3_busy`): 復号が QSO のロジックに渡るのは、スロット終了の 230 ms 後です (復号ログを受け渡しの後にし、SNR の基準を受信中に足し、emit の探索と準備ができた復号をコア 1 と分ける前は 396 ms)
  (`docs/notes/FT8_WINDOW_AND_COARSE_DESIGN.md` の section 36h。試して取りやめた案もそこにあります)。

## Streaming RX pipeline アーキテクチャ

Phase E 以降のパイプライン (`embedded-poc/embedded-shared/src/`
配線済) は **キューベース、per-slot 単一所有** — 共有可変状態
なし、notify-and-out-pointer 分離なし:

```text
wav_sim / I2S キャプチャ (PRO_CPU, prio 4)
  │
  │  ChunkMsg = Samples(Vec<i16>) | SlotEnd { wav_idx, total_samples }
  ▼
chunk_q (depth 4)
  │
  ▼
stage1_inc worker (APP_CPU, prio 3)
  │  内部: per-slot WorkerCtx { audio, spec, allsum_head/tail,
  │                              next_pair, … }
  │  ペア 92 着地と同時 (SlotEnd の ≈ 200 ms 前) に SpecBundle を
  │  送出し、main がキャプチャ尾部で stage 2 を開始できる
  │
  ├──▶ spec_q (depth 2): SpecBundle { spec, allsum_head, allsum_tail }
  └──▶ slot_q (depth 2): Slot { audio, wav_idx, inc_total_us, slotend_us }
       (SlotEnd ChunkMsg 後)
       │
       ▼
main / decode タスク (PRO_CPU, prio 6)
       │  spec_q recv → stage 2 (coarse_sync_split_with_allsum, dual-core)
       │              → fine sync (fine_sync_12k, dual-core; CoreS3 のみ)
       │              → 音声 prefix 上で "ready" 候補の pass 2 + stage 3、
       │                続いてテールウィンドウで粗位置再試行
       │                (slot_q にスロットが届いたら停止)
       │  slot_q recv → フルスロットで "deferred" 候補の pass 2 + stage 3
       │              → 残りの粗位置再試行
       │              → メッセージごとに 1 行
       ▼
DecodeResult[]
```

`dual_core` が stage 2 / pass 2 / stage 3 dispatch 用に別の
FreeRTOS Queue 群 (job キュー 1 本 + per-variant result キュー)
を export。所有権移譲はすべてキュー上の `Box::into_raw`
raw-pointer item 経由 — host の `mpsc::sync_channel` 相当の
semantics。

パイプライン不変条件:
- キャプチャタスクは 1 slot 分の Samples / SlotEnd を FIFO 順で
  送る。
- `stage1_inc` は 1 slot あたり SpecBundle を最大 1 回送出する
  (`next_pair == N_PAIRS` の初回、またはペア 92 が来なければ
  `finalize_slot` の fallback)。
- main は受信 FIFO 順で SpecBundle ↔ Slot をペアリング。
- main は `STAGE3_RESULT_Q` recv で return 前にブロックするので、
  worker 側 raw pointer (audio、cs scratch、work-stealing slot
  配列) は呼び出し中 worker のアクセスより長く生きる。

`embedded-poc/embedded-shared/src/pipeline.rs` (キュー helper +
`ChunkMsg` / `SpecBundle` / `Slot` 型) と
`embedded-poc/embedded-shared/src/dual_core.rs` (work-stealing
stage 3 dispatch + Job enum) 参照。

### CoreS3 の per-slot デコード: fine sync、再試行、key-up 基準の打ち切り

`decode_block` の組込み本体は 0.6.3 以降、host の per-candidate fine
refine を省いていた — 上流はそれを組込みプランナが持たない 192 000 点
FFT で切り出したベースバンド上で計算する — ので、候補は coarse sync の
3.125 Hz / 40 ms グリッドのままデコードされていた。CoreS3 の per-slot
パイプラインは coarse sync と prefix 分割の間で
`mfsk_core::ft8::decode_block::fine_sync_12k` を実行する
（`DecodeConfig::fine_sync`）。`ft8b.f90` の Stage A/B/C を 12 kHz 音声
上で行い、各 Costas シンボルを 60 サンプル bin に 1 回だけ混合して、各
Stage はその再加算で済ませる。

これに伴う 3 点は、すべて `dual_core::run_speculative_slot` にある:

- **粗位置での再試行。** refine 位置で stage 3 に失敗した候補を、粗位置で
  1 回だけ試し直す。fine sync 単独では粗位置なら復号できる局を消して
  いた。再試行があって初めて純粋な上積みになる。再試行は最も価値の低い
  仕事（host ミラーで 7〜13 件から 1 スロットあたり 0.26〜0.46 局）なので、
  early 経路の再試行はテールウィンドウでのみ走り、スロット到着と同時に
  取得を止める。残りは deferred 候補を含むすべての初回試行が終わってから。
- **メッセージごとに 1 行。** fine sync は隣接する粗セルを同じ搬送波に
  寄せる。結果はスロット数・グリッドロック判定・QSO 状態機械に渡る前に
  重複除去される。
- **key-up に固定した stage 3 の打ち切り**（`DecodeConfig::key_up_guard_ms`、
  `Stage3Stop`）。`budget_ms` は SpecBundle 到着から数え、それが slot end の
  1 336 ms 以上前だと仮定していた。実測はグリッド位置により 1 027〜1 936 ms
  で、1 336 ms を下回ると締切自体が自局の key-up（slot end + 0.5 s）より後に
  来た。現在は key-up からガードを引いた時点でも取得を止め、slot end は
  スロット受信前から `slot_q` を peek して得る。ガードは当初 320 ms だった（締切は取得を
  止めるだけで、BP 中の候補は最後まで走り、それが最大 313 ms 続いたため）。
  **現在は 0**。この余裕が買っていたものは制約ではなかった — 0.5 s が実際に
  何に使われるか、およびこの打ち切りが表現していないもう一つの締切について
  は[送信周期の定義（WSJT-X 本家）](#送信周期の定義wsjt-x-本家)を参照。

| `qso3_busy` を CoreS3 パイプラインで | 1 スロットの復号数 | slot end からの終了 |
|---|---:|---:|
| 変更前（2026-09-16） | 6 | ~80〜100 ms |
| fine sync + 再試行 + key-up 打ち切り（2026-09-18） | **10** | 158〜291 ms |

基板の数値は `MFSK_CORES3_SIM` のキャプチャ
（`embedded-poc/m5stack-cores3-app/logs/sim_*_2026-09-1{6,8}.log`）。設計を
計測した host 再現は基板自身の `p1/ready/defer/dec` と呼び出し単位で照合
した `mfsk-core/tests/ft8_embedded_pipeline_mirror.rs`。

**2026-09-20 時点で fine sync は3ボードとも再び無効。** 上の 10 局/スロット
は fine sync 有効かつ締切なしでの計測値であり、実電波では約 292 ms が early
パスの先頭から削られるだけで見返りがない（`cut` が 0 → 3, 15, 10, 11 に増え、
3 スロットが key-up を超過）。`MFSK_FT8_FINE_SYNC` は選択肢として残してある
— 両側とも計測済みで、答えは予算次第で反転するため。
`MFSK_FT8_KEY_UP_GUARD_MS` も同様に全ボードで 0。

### 送信周期の定義（WSJT-X 本家）

上の key-up 打ち切りが前提にしている数字は、すべて WSJT-X のソースに
定数として入っている。FT8 で、T/R 周期の境界を t = 0 とすると:

```text
 0.000 s  境界。ここで送信ウィンドウが開く —
          m_bTxTime = (t2p >= tx1) && (t2p < tx2)、tx1 = 0
          (widgets/mainwindow.cpp:4552, 4596)。同じパスで送信メッセージ
          が auto-sequencer から取られ (txMsg = ui->txN->text()、
          mainwindow.cpp:4657-4663)、PTT が上がる
          (transceiver_ptt(true)、mainwindow.cpp:4711)。条件は
          fTR < 0.75 だけで、遅れた開始も許される。
 +txDelay リグが PTT を確認 → ptt1Timer が
          Configuration::txDelay()（既定 0.200 s、
          Configuration.cpp:3720。FT4 は固定 20 ms、
          mainwindow.cpp:4375-4376）待ってから startTx2()
          (mainwindow.cpp:1491)。
 0.500 s  送信音声開始。Modulator::start が無音を詰めて波形をちょうど
          ここに置く: delay_ms は FT8 で 500、FT4 で 300、その他 1000
          (Modulator/Modulator.cpp:163-168)。開始が遅れた場合は**ずらさず
          切り詰める** — m_ic = (mstr - delay_ms) * frameRate / 1000
          (Modulator.cpp:192-198) — グリッドは手放さない。
          デコーダ側の基準も一致: xdt = xdt - 0.5
          (lib/ft8_decode.f90:210)。
13.140 s  送信音声終了: 79 × 1920 / 12000 = 12.64 s。
13.640 s  m_bTxTime が閉じる。tx_duration("FT8") = 1.0 + 12.64
          (helper_functions.cpp:7) — 音声終端の 1 s 後までのガードで
          あって、送信が伸びるわけではない。
15.000 s  周期終了。
```

ここから2つ帰結する。どちらも逆に取りやすい。

**0.5 s はトランシーバのものであって、デコーダのものではない。** WSJT-X は
この 0.5 s を PTT 立ち上げ・リグの切替・モジュレータの無音詰めに使う。
メッセージは境界の時点で既に確定している。`txDelay` はこの 0.5 s に
**足される**リードではなく、**内側**で消費される。

**したがって 0.5 s の内側で終わったデコードは、その周期の応答には間に合わ
ない。** `FT8_KEY_UP_AFTER_SLOT_END_US` が stage 3 をそこまで走らせるとして
も、である。締切は2つあり、このパイプラインは片方しか表現していない:
stage 3 の候補取得は slot end + 0.5 s で止まるが、**何を送るか決める**方は
slot end までに終わっていなければならない。実電波（2026-09-19、118スロット、
`logs/udp_ts_2026-09-19.log`）では `post_slotend` が中央値 332 ms /
p90 479 ms — 表現されている締切には常に収まり、応答の締切は大半のスロットで
超えていた。今は送信しないので問題が出ていないだけで、送信が入ったら
見るべき数字は `post_slotend` 対 **0** であって、対 500 ではない。

**この結論は「メッセージは境界で確定する」ことを前提にしている。** それは
WSJT-X の GUI の作りであって、電波側の要件ではない。メッセージを最初に
必要とするのは波形であって PTT ではなく、しかもこの基板は USB 音声の VOX で
リグを送信させるので PTT という手順自体がない。FT4 の節でこれを詰めた。
FT8 については**まだ再評価していない** — 再評価すれば応答の締切は slot end
から音声開始（slot end + 0.5 s）へ移り、つまり
`FT8_KEY_UP_AFTER_SLOT_END_US` が既に表現している位置に重なる。

それでも 0.5 s を残すのは正しい。stage 3 の late パスはフルスロットを必要と
し、フルスロットは境界まで存在しないからである。0.5 s があるから late パスが
成立している — これは送信側からの借金であり、送信するビルドは返す必要がある。

WSJT-X 自身はこの選択を迫られない。`jt9` が別プロセスで、
`MainWindow::decode()` は前のデコードが走っている間、新しいデコードを
**開始しない**だけだからである。この基板は送信機を駆動することになるコアで
デコードしており、本家が考慮しなくてよい条件下にある。

### FT4: 応答は音声開始までに確定していればよい

2026-09-21 に決着。FT4 の 7.5 s 周期では上のどの時刻が効くのかを曖昧に
できない。以前ここでは本家を「内部矛盾」と書いたが、矛盾ではなかった。

**本家が固定している値**（すべてソース実読。行番号は v3.3.0-beta6）:

| 箇所 | 値 | 意味 |
|---|---|---|
| `Modulator/Modulator.cpp:167` | `delay_ms = 300` | 波形は周期開始 0.300 s に PC を出る |
| `lib/ft4/ft4sim.f90:91` | `k = nint((xdt + 0.5)/dt) - NSPS` | **DT = 0 は最初の有効シンボルが 0.500 s に来ること**。105 シンボルの波形はその手前に 48 ms のランプを 1 シンボル持つ |
| `lib/ft4_decode.f90:477` | `xdt = ibest/666.67 - 0.5` | デコーダも同じ 0.5 s 基準 |
| `widgets/mainwindow.cpp:4376` | `if (m_mode == "FT4") delay_ms = 20` | FT4 はリレーのシーケンサを待たない |
| `widgets/mainwindow.cpp:2862` | `samples = 21*3456` | WSJT-X の受信側は周期の 6.048 s 分をデコードする |

最初の有効シンボルは 0.348 s に PC を出るので、遅延ゼロの経路なら
**DT −0.15 s** でデコードされる。WSJT-X は FT4 を約 150 ms 早く出している。
素直に読めば送信系（サウンドカード、リグ、PTT／VOX）の遅延分で、FT4 は
`txDelay` を 20 ms に固定しているのでそれを吸収する場所が他にない。ただし
本家にそう書いたコメントはなく、この文書もあるふりはしない。いずれにせよ
0.3 と 0.5 は矛盾ではない。前者は音声が出る時刻、後者はフレームが着く
べき位置である。

**メッセージは波形が始まる時点で存在していればよく、それより前である
必要はない。** WSJT-X が境界で確定させるのは `guiUpdate` が PTT を上げるのと
同じパスでメッセージを読むからで（`mainwindow.cpp:4657-4711`）、PTT は中身を
必要とせず、波形は必要とする。この基板は IC-705 を **USB 音声の VOX** で
送信させるので別途の PTT は存在せず、**音声が出た瞬間に送信がアクティブに
なる**。

`ft4_rx::CAPTURE_CLOSE_SAMPLES`（相手が送信する周期の 6.775 s）から測って:

```text
 周期 N — 相手が送信、この基板は受信
 0.000 s  相手の境界。相手のメッセージ確定と PTT
 0.300 s  相手の音声開始（最初の有効シンボル 0.348 s）
 5.340 s  相手の音声終了（105 × 576 / 12 000 = 5.04 s）
 6.775 s  捕捉終了（0 ms）             -> 候補ループ開始

 周期 N+1 — この基板が送信
 7.500 s  境界（725 ms）               -> 何もしない: VOX なので PTT なし
 7.8 - e  応答確定（約 1 025 ms）      -> 符号化と最初の USB バッファ
 7.800 s  USB 音声開始（1 025 ms）     -> IC-705 が VOX で送信
 7.848 s  最初の有効シンボルが基板を出る
~7.95 s   VOX＋リグ遅延の後に電波が出る -> 相手側で DT ≈ 0
12.840 s  音声終了
```

帰結は3つ:

- **応答の締切は捕捉終了から約 1 025 ms。** 境界の 725 でも、2026-09-21 まで
  `ft4_rx::TX_TURNAROUND_BUDGET_MS` が持っていた 1 225 でもない。後者だと
  音声は 8.0 s に出てフレームは約 200 ms 遅れる — 相手側で DT ≈ +0.2、±1.0 s
  の探索窓の内側ではあるが、相手が自分の時計誤差に必要な余裕を削る。
  捕捉中のベースバンド生成と粗探索で golden の 11 局すべてが CoreS3 上で
  この締切に収まったので、カットも現在はこの締切である。
- **間に合わなかったデコードも捨てない。** その応答には遅いが、画面と
  次々の選択には使う。WSJT-X は送信のためにデコードを止めず、この基板に
  カットがあるのは送信機が必要とするコアでデコードしているからにすぎない。
- **音声をどこまで遅らせてよいかは相手側が決める。** WSJT-X の受信側は周期の
  6.048 s を見るので、5.04 s のフレームが丸ごと入るには相手の境界から約
  1.0 s 以内に始まっている必要がある。

**未解決**: 約 150 ms は WSJT-X が PC のサウンドカードを想定した余裕である。
CoreS3 の UAC 出力経路と IC-705 の VOX 立ち上がりの実遅延は測っておらず、
DT = 0 の「近く」ではなく「上」に着地させるには、この基板の送信を別の
受信機でデコードして DT を読む必要がある。

### 粗同期の探索窓は従属変数である

`stage1_inc` はペア 87 でスペクトログラムを emit し、行 0..173 が埋ま
る。ブロック 2 の最後の Costas シンボルは行 162 にあるので、lag 11 行
までは実データの中に収まり、12 行では収まらない。**0.88 s がこの emit
点の被覆する最大 lag** であり、これが `stage1_inc::max_lag_s` である。

これより広く探索しても、派手には壊れない。埋まっていない行は存在して
値が 0 であり、どちらの総和にも寄与しない。スコアは自己正規化された比
なので、**天井を超えた lag は少ないシンボル数で採点され、全シンボルで
採点されたものと対等に競合する**。

出荷値は `1.0` だったが、`jz = round(lag / 0.08)` により 13 行 =
±1.04 s になっていた。行グリッドが許す全幅をホストミラーで掃引した
結果（fixed-point、録音あたり 51 位相、`mirror_partial_block2_policies`）:

| 窓 | lag 段数 | `qso3_busy` | `qso1` | `qso2` |
|---|---|---|---|---|
| ±0.80 | 21 | 331 | 88 | 87 |
| **±0.88** | **23** | **337** | **118** | **115** |
| ±0.96 | 25 | 335 | 116 | 112 |
| ±1.04 | 27 | 335 | 112 | 112 |

3 録音すべてで極大、局の消失なし、粗同期の計算量は 15 % 減。実機では
30 スロットで 9.97 ± 1.80、ベースライン 63 スロットの 8.54 ± 1.93 に
対する差が出たが、これはバンドが開いていく時間帯の前後比較である。
ブロック交替ハーネス (`MFSK_FT8_LAG_AB`) で 24 スロット測ると窓自身の
寄与は +0.50 で、ホスト掃引と整合する。統計ではない方の結果として、
deferred 候補がスロットあたり 1.27 から 0 になった。フルスロットを必
要としていた候補が、旧窓の両端にいた候補そのものだったからである。

`decode_pipeline` は窓を `SPEC_EMIT_MAX_LAG_S` にクランプする（一致を
信じるのではなく）。emit 点を動かせば天井も動く。

### CoreS3 のスロットグリッド取得

時刻が同期していない場合、FT8 コントローラはスロットグリッドを電波から
決める（#356）: 十分デコードできたスロットでロックして保持し、そうでない
スロットが続けば 25 s のキャプチャから再取得する。基板で見つかった修正が
3 つある:

- **キャプチャのスロット内オフセットを加算する。** キャプチャは取得が
  arm された時点、つまりスロットの途中から始まり、位相はその先頭サンプル
  から測られる。加算しないと、スロット内 ~1 s から始まったキャプチャで
  グリッドが 1.1 s 足りず（per-slot 探索の外。当時は ±1.0 s、現在は ±0.88 s）、2 回目の取得が
  必要になり、約 3 分デコードが出なかった。残る誤差は試行デコードの
  中央値バイアスで、どちら向きにも ~0.2 s。
- **すべての試行位相をデコード数で順位付けする。** 何か 1 つでもデコード
  できた最初の位相でグリッドを決めない。
- **フルスロットだけが判定に加わる。** クロックアンカー直後の部分スロット
  は残った音声だけを持つので、そのデコードはグリッドの正しさを示さない。
  表示はするがロックにも不調カウントにも使わない。この修正が防ぐ状況は、
  基板ではまだ観測できていない。

## バイナリフットプリント (Core2 リファレンス、`xtensa-esp32-elf-size -A`)

| Region | 0.5.x BASIS | 0.6.4 Goertzel | 中身 |
|---|---|---|---|
| **IRAM** (`.iram0.text` + `.iram0.vectors`) | **69 KB** | **69 KB** | esp-idf 割込ハンドラ、Wi-Fi/BT IRAM 常駐ルーチン |
| **DRAM** (`.dram0.data` + `.dram0.bss`) | **76 KB** | **~16 KB** | 内部 RAM 静的データ: spectrogram cache + esp-idf statics。BASIS scratch (60 KB) は 0.6.4 で除去。 |
| **Flash text** (`.flash.text`) | **448 KB** | **~448 KB** | App + esp-idf コード |
| **Flash rodata** (`.flash.rodata`) | **1.21 MB** | **1.21 MB** | 読み取り専用データ — **オフライン実音源 bench 用に 3 本の baked WAV (~1.08 MB) を含む** |
| **総 app バイナリ** | **~2.0 MB** | **~1.94 MB** | `espflash flash` 書込量 |

baked WAV asset (1.08 MB) と同梱 esp-idf ランタイムを引くと、
`mfsk-core` 本体 + M5Stack Core2 example glue は flash text に
おおよそ **150–200 KB** 貢献。IRAM/DRAM 合計値には esp-idf が
含まれており、ライブラリ本体は IRAM 要求なし、Phase 1.7.7 以降は
**内部 DRAM scratch 要求も無し**。スロットあたり working set
合計: ~120 KB cs Box × 1 + ~360 KB spectrogram (PSRAM) + ~12 KB
BP scratch (Q11i16、0.6.2 以降。0.5.x の Q3i8 期は ~6 KB だった)。素の ESP32 (PSRAM なし) では 320 KB SRAM で
spectrogram を回せない — 本番向け WAV 入力に対し組込パスは PSRAM
必須。

**BASIS 除去で空いた 120 KB の内部 DRAM** がまさに M5StickS3
Qso モードの双方向 I2S DMA に必要な量。この alloc が今は初回で
成功する。

## 後から読み込むアプリ: 小さな窓に入る 1 つのリロケータブルなイメージ

実行時にアプリを固定サイズの窓へ読み込み、再配置するホストがあります。icap-sdk のローダ (同リポジトリの
`tools/app.ld`、`tools/mkapp.py`) は 0 番地にリンクしたイメージを受け取り、その `R_ARM_ABS32` のワードを書き換えます。
MOVW/MOVT の絶対再配置は拒否します。条件を満たすかどうかを決めるのは最終リンクとそのフラグで、ライブラリのソースではありません。
icap-sdk の Q65.APP (mfsk-core 0.10.1 + 同リポジトリのパッチ、Q65-60D デコーダ、armv7a-none-eabihf、gcc 13.2、2026-12-02) で、
76 KiB の窓 (IC-9700) と 80 KiB (IC-705) に対して測りました:

| 段階 (測った順) | text + rodata + data + bss |
|---|---|
| 分割イメージ用のビルドをそのまま 1 つのイメージにしたもの | 99 360 B |
| `wsjt77::unpack77` を直接呼ぶ (コールサインのハッシュ表を使わない) ので `unpack77_with_hash` がリンクされない | 95 472 B |
| アプリの大きなバッファ 4 つ (13 312 B) を起動時にホストのヒープから取る | 82 240 B |
| BP の置換表 (4 032 B) を初回使用時にヒープ上で作る | 78 704 B |
| 60D の探索が使う Lorentzian の 4 行だけ (0.10.1 ではパッチの `lorentz_taps_with` 経由。この版で同じことをするのは `FadingRow::with_taps`) | 75 136 B |

必要なこと:

- **Rust: `-Ctarget-feature=+no-movt`**。gcc の `-mword-relocations` に当たるものです。これがないと LLVM は MOVW/MOVT の
  絶対再配置を 22 個 (すべて BP の 1 つのカーネル内) 作り、パッカーがイメージを拒否しました。付けるとアドレスはすべて
  リテラルのワード (`R_ARM_ABS32`、755 個) になり、コードは 24 バイト小さくなりました。このフラグでのデコード速度は測っていません。
- **大きなバッファは `.bss` ではなくホストのヒープから**: `.bss` は窓の中に置かれます。
- **計算で作れる表** (GF(64) の置換、4 KB) はヒープ上で 1 度だけ作る。
- **`FadingRow::new` の代わりに、拡がりの探索が使う行だけを渡す `FadingRow::with_taps`**: `new` はそのモデルの 64 行を
  すべてリンクします (Q65-60D の 4 行では `.rodata` 4 144 -> 752 バイト。beta11 の掃引で、beta13 では 7 行に届き、再測定していません)。
- **コールサインのハッシュ表を使わないなら `wsjt77::unpack77` を直接**: `MessageCodec::unpack` の呼び出しはハッシュ表の経路を
  リンクに残します。

デコード結果は変わりませんでした: 変更前と後のデコーダは、mfsk-core の 60D EME ゴールデン録音と、合成した Q65-60D の
フレーム 32 本 (-18〜-28 dB、白色雑音) で、ホスト上で同じ結果を出しました。イメージはパッキングまでで、無線機では動かしていません。

## プロトコル別の組込ステータス

| プロトコル | 実機への経路 | 状況 |
|---|---|---|
| **FT8** | `ft8::decode_block`、`fixed-point` 整数パイプライン | **オンエアでデコード中。** IC-705 の 40 m で1スロットあたり6〜8局（CoreS3、2026-08-23/24）。同じパイプラインで `qso3_busy` は fine sync 込みで1スロット10局（2026-09-18、[詳細](#cores3-の-per-slot-デコード-fine-sync再試行key-up-基準の打ち切り)）。基準ターゲットであり、[性能ベンチマーク](#性能ベンチマーク)の数値はすべて FT8 |
| **FST4** | 汎用 `engine::pipeline` + `fft-extern` — **`decode_block` の移植なし** | **オンエアでデコード中**（CoreS3）。FST4-60 の実機時間は `no8_osd` で 13.6 s、締切重視の既定値で ~7 s 予算の約 1.95 倍 |
| **FT4** | 汎用 `engine::pipeline`、ホスト f32（LX7 では `fixed-point` の方が*遅かった*、#198） | **オンエアでデコード中**（CoreS3） |
| **WSPR** | `fft-extern` 経由のホスト `wspr::decode` f32 と `wspr::ddc` | **オンエアで 1 度デコードした**（`slot 1 src=uac decoded 1 station(s)`）。110 s の締切に対し 82.8〜90.1 s で decode 完了。**CoreS3 の WSPR 受信アプリは 2026-09-30 に削除**。デコーダ層の成果と計測ベンチ（`m5stack-s3`）は残る |
| **JTTY** | — | **host のみ。** host では実装済み（#477、P0〜P5: 受信器・C ABI・Kotlin・Swift・テキストパッカー）。受信器は FFT（`fft-rustfft` または `fft-extern`）を要し、ワイヤレベルは要さない。`alloc,jtty,fft-extern` は feature matrix に入っている。P6（組込受信器）は別判断で、未着手 |
| **Q65 / JT9 / JT65** | — | **ビルドは通るが未駆動。** #390 で `fft-rustfft` の強制を撤去。FFT はすべて `engine::fft` 経由、モジュールは `std` ではなく `alloc::` と `num_traits::Float` を使い、JT9 の `downsam9` は逆 FFT を明示的に正規化する。`alloc,<mode>,fft-extern` は feature matrix に入っている。足りていないのはコンパイルの先で、固定小数点パスもボードアプリも実機計測も無い |

**FST4 は `decode_block` を移植せずに実機へ到達した**（issue #306）。
FT4 も同じ道を通った。`decode_block` があるのは FT8 自身の
ダウンサンプル鎖が 192 000 点 FFT を要するからで、特定の FFT を回避する
手段であって「チップで動く」の定義ではない。長く逆に思われていたので
明記しておくと、`fst4` は**ホスト専用 feature ではない** —
`alloc,fst4,fft-extern` で型検査が通る。

### FST4 と FT4 のチューニング履歴

FST4 と FT4 を組込予算に収めるには、それぞれ 18 回と 9 回の実測が
必要だった — 時間が実際どこへ行くのか、どの OSD レバーが本物か、
`no8_osd` が何と何を交換しているのか、どの「回帰」が測定の側の産物
だったのか。これらはリファレンスではなく測定日誌なので、他のスイープと
同じ場所に置いてある:

- [`FST4_BENCHMARK_LOG.md` §17](../notes/FST4_BENCHMARK.md) — 実機での18回の
  試行と、`decode_rung_major` の `offsets` がデコーダ側ではなく呼び出し側の
  判断になった経緯。
- [`FT4_BENCHMARK_LOG.md` §50](../notes/FT4_BENCHMARK.md) — そもそもビルドを
  通すまでに要したこと、ボトルネックが統計的でなく構造的である理由、
  候補数の過剰の修正。

### 実機 UAC ブリングアップ

issue [#163](https://github.com/jl1nie/mfsk-core/issues/163) — USB Audio
Class キャプチャパスの IC-705 実機確認 — は **2026-08-23 に解決**した。
WiFi を張ったまま10分間途切れなく、125 MB、エラーゼロ
（`embedded-poc/m5stack-cores3-app/logs/uac_stream_2026-08-23.log`）。

ブリングアップのチェックリストは、次にこのパスが壊れたときのために
残してある: [`UAC_BRINGUP_CORES3.md`](../notes/UAC_BRINGUP_CORES3.md)。
ボードに触る前に `embedded-poc/CLAUDE.md` の「USB host VBUS on CoreS3」と
「Stacks, heaps, and the space between them」を読むこと。

### 同じ USB ケーブルでの送信

2026-09-20 まで受信専用で、同日に最初のフレームが無線機へ届いた（デ
ジタル無音として）。この実験で確定したのは、この tree のどこにも書か
れていなかった制約である。

**音声デバイスは無線機ではない。** IC-705 は内蔵 TI ハブの後ろに3デ
バイスとして列挙される。ハブ自身 (`0451:2046`)、CI-V のシリアル対を
2系統持つ Icom の CDC 複合デバイス (`0c26:0036`)、そして **PCM2901
オーディオコーデック** (`08bb:2901`)。音声 OUT はこのコーデックの
インタフェース 1、音声 IN はインタフェース 2 である。

**開けるのは 48 kHz モノラル 16 bit だけ**で、制限は無線機側ではなく
ホストコントローラ側にある。無線機が申告しているにもかかわらず、
`uac_host_device_start` は 2ch / 16bit / 48 kHz を
`ESP_ERR_NOT_SUPPORTED` で拒否する。拒否しているのは `hcd_pipe_alloc`:

```text
E HCD DWC: EP MPS (192) exceeds supported limit (128)
```

ESP32-S3 に HS PHY は無いので `otg_dfifo_depth` は 256 行。既定の
`CONFIG_USB_HOST_HW_BUFFER_BIAS_BALANCED` では
`ptx_fifo_lines = 256/8 = 32` となり、periodic-OUT の MPS 上限は
`32 * 4` = **128 バイト**になる。無線機側の OUT alt 設定:

| alt | フォーマット | maxpkt | レート |
|---|---|---|---|
| 1 | 2ch 16bit | 192 — 上限超過 | 32k / 44.1k / 48k |
| **2** | **1ch 16bit** | **96** | 32k / 44.1k / 48k |
| 3 | 2ch 8bit | 96 | 同上 |
| 4 | 1ch 8bit | 48 | 同上 |

16 bit を保てるのは alt 2 だけ。FT8 の送信は元々モノなので失うものは
無いが、**ストリームもモノとして書かねばならない**。ドライバは受理し
たチャネル数から等時パケット長を決めるので、L = R を流し込むと無線機
がペーシングしている量の2倍を渡すことになる。

**`CONFIG_USB_HOST_HW_BUFFER_BIAS_PERIODIC_OUT` に手を伸ばさないこと。**
上限は ~824 B に上がり alt 1 が通るようになるが、RX FIFO が 160 行か
ら 34 行に落ちる。等時 URB 予算で音声の 2.6〜6.5 % を失った経緯のあ
る基板である（`embedded-poc/CLAUDE.md` 参照）。受信機において、送信
フォーマットのために受信 FIFO を売るのは筋が悪い。

実測、2回とも同一 (`MFSK_CORES3_TX_PROBE=1`、振幅 0): 20 ms のチャン
ク 632 個を **12 603 ms** で送出、音声長 12 640 ms に対し 0.3 % 短い。
つまりこの基板の合成能力ではなく、リング自身のバックプレッシャで律速
されている。GMFSK 合成は `engine::dsp::gfsk::GfskStream`（`sinf` では
なく回転位相子）で、20 ms チャンクあたり約 440 us。

**これはプローブであって送信経路ではない。** 列挙コールバックから走
り、フレームの 12.6 秒間そのタスクを占有する。`RxConnected` はその後
ろで待つので、毎回の捕捉で1スロットを失う。実際の送信機はスロット
グリッド上で QSO ステートマシンから駆動される必要がある。フェーズ計
画は `m5stack-cores3-app/CLAUDE.md` の "TX/QSO feasibility" を参照。
振幅を 0 以外にして走らせる前に、無線機の `PTT SOURCE` が `VOX` でな
いことを確認すること。

## WSPR on embedded

上記とは構造的に別の、2つ目の組込ストーリー — WSPR は `decode_block`
も `fixed-point` も一切通らない。host と
同じ `wspr::decode` の f32 パスを `fft-extern` 経由でそのまま
device 上で走らせ、新規追加は 1 つだけ: `wspr::ddc`、streaming
down-converter。参照デコーダのスロット全体 FFT チャネライザ
(`wspr::baseband::decimate_to_baseband`) は S3 上で全く動かせない
— 11.25 MiB の `Complex<f32>` バッファを 1 474 560 点 FFT で必要と
し、2 の冪でもなく `esp-dsp` の 8,192 上限も超える。`wspr::ddc` は
1500 Hz でミックス (ちょうど Fs/8 なので 8 要素テーブル、毎サンプル
の三角関数なし)、単段 FIR ローパス、32 サンプルごとの間引き —
状態は約 25 KB、スロット長に非依存。参照チャネライザとの等価性は
仮定ではなく実測: golden 9/9、AWGN sweep は全 SNR で 500 trial/セル
に対し 1 trial 差以内、phantom は双方 0。

Cargo feature ([組込利用向け Cargo feature](#組込利用向け-cargo-feature)
の一般形も参照):

| Feature | 変わるもの | 既定 |
|---|---|---|
| `wspr` | WSPR プロトコルの配線。単体では TX-only 組込ビーコンビルド — FFT backend 不要。 | off |
| `wspr-ddc` | 参照のスロット全体チャネライザではなく streaming down-converter を選択。host は正確な参照実装のまま。組込は選択の余地なし — 参照実装はそこでは動かない。 | off (組込の `wspr-bench` が on にする) |
| `wspr-fano-cap-fast` | Fano デコーダの cycle budget を 5 000 cycles/bit に制限 (`wsprd` 自身の既定は 10 000、host はこちらを使用) — 120 秒スロットの締切が必要とする wall-clock と引き換えに床の感度を払う。 | off |
| `wspr-pass2-topn` | pass-2 候補を refined sync でランク付けし上位 2 件のみ deep-process (dual-core の分割と一致)、全 survivor に対するフルラダーの代わりに。 | off |

Device (M5Stack CoreS3、WiFi associate 継続、dual-core): 4 スロット
連続の定常状態でデコードは 110 秒締切 (120 秒スロット − spot
アップロード予約 10 秒) に対し 82.8〜90.1 秒、全スロットで golden
9/9 維持。ダウンコンバートは実際のデューティサイクルで前スロットの
デコードと並走し (両者は重なる — 1 スロットの ~114 秒キャプチャ
窓は 1 回のデコードより長い)、18.5〜24.1 秒かかる。うまくいかな
かった試みも含めた計測の全記録 (再挑戦を防ぐため削除せず保持) は
[`docs/notes/WSPR_EMBEDDED_MEASUREMENT_RESULTS.md`](../notes/WSPR_EMBEDDED_MEASUREMENT_RESULTS.md)、
これらの数字が出てくる実行可能なベンチは
`embedded-poc/m5stack-s3/src/bin/wspr_bench.rs`（CoreS3 側の同名バイナリは WSPR 受信機と
共に 2026-09-30 に削除した。どちらも `embedded_shared::apps::wspr_bench` への薄いシムだった）。

**実音声キャプチャと、その上に作った受信アプリ**。上記は全て WAV 給餌 / 合成ベースバンドに
対する計測。UAC 実機検証 [#163](https://github.com/jl1nie/mfsk-core/issues/163) は
**2026-08-23 に完了** — FT8 controller 側で、WiFi 接続を保ったまま 192,512 B/s・エラー 0 で
10 分連続キャプチャを確認した。同じ `uac.rs` の上に CoreS3 の WSPR 受信アプリ
（`apps/wspr.rs`、WSJT-X の `Network/wsprnet.cpp` から移植した wsprnet.org へのスポット
送信つき）を作り、実機で `decoded 1 station(s)` を 1 度出したが、それ以上の時間は実機の
無線機で運用されず、wsprnet の経路も実エンドポイントに対しては一度も動かしていない。
**2026-09-30 に削除した**（#313 もこれで閉じた）。送信部、WSPR のバンド表、WSPR の設定も
一緒に削除した。この節で計測済みとして述べた内容 — ストリーミングのダウンコンバータ、
デュアルコアのワーカー、Fano の予算、82.8〜90.1 s の定常状態 — は `mfsk-core` と
`embedded-shared` のデコーダ層の成果で、残る。

