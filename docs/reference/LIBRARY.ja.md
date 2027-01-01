# mfsk-core — Rust API リファレンス

> **English:** [LIBRARY.md](LIBRARY.md)

WSJT-X の微弱信号デコーダ群 — FT8・FT4・FST4・WSPR・JT9・JT65・Q65・
MSK144・JTTY — に加え、実験的で WSJT 由来ではない `uvpacket` モードを、
1つの汎用コアの上に純 Rust で再実装したもの。コア
(`engine` / `fec` / `msg`) はプロトコル非依存で、各プロトコルは FEC
コーデック・メッセージコーデック・sync モードをそこへ挿す zero-sized
type である。配線済みの全プロトコルが同じ受信フロー
`coarse-sync → refine → LLR → FEC decode → message unpack` を通り、
その上にプロトコル毎の戦略が重なり、WSJT-X 自身のモデルに沿った 1 つのデコード API が
それを駆動する: モードごとに永続する `Decoder<P>` を、WSJT-X のパラメータブロックで
設定する（[§2](#2-デコード-api)）。MSK144 と JTTY はこのコアの中ではなく
横に置かれている。どちらもスロットを持たないので `Protocol` 型を持たない
([§3.1](#31-プロトコル毎の汎用-vs-専用))。

本書は Rust ホスト API を扱う。他の読者は:

| 目的 | 参照先 |
|---|---|
| C・C++・Kotlin・Swift から呼ぶ | [`BINDINGS.md`](BINDINGS.ja.md) |
| `no_std` / 固定小数点 / MCU | [`EMBEDDED.md`](EMBEDDED.ja.md) |
| 見つかった順にデコード結果を受け取る | [`STREAMING.md`](STREAMING.ja.md) |
| バッジと 20 行のクイックスタート | [`README.md`](../../README.md) |
| ある設計が*なぜ*そうなったか | [`../notes/DESIGN_RATIONALE.md`](../notes/DESIGN_RATIONALE.md) |

## 目次

- [1. クイックスタート](#1-クイックスタート)
  - [1.1 使い方の場面ごとに: デコーダは持ち続けるもの](#11-使い方の場面ごとに-デコーダは持ち続けるもの)
  - [1.2 0.12 からの移行](#12-012-からの移行)
  - [1.3 0.13 からの移行](#13-013-からの移行)
  - [1.4 0.14 からの移行](#14-014-からの移行)
- [2. デコード API](#2-デコード-api)
  - [2.1 `Decoder<P>`](#21-decoderp)
  - [2.2 `DecodeParams` と `Depth`](#22-decodeparams-と-depth)
  - [2.3 早期デコードと計算予算](#23-早期デコードと計算予算)
  - [2.4 ストリーミング配信](#24-ストリーミング配信)
  - [2.5 Extras と `Decoder` の外にあるプロトコル](#25-extras-と-decoder-の外にあるプロトコル)
  - [2.6 メッセージの受理](#26-メッセージの受理)
  - [2.7 広帯域 IQ 入力](#27-広帯域-iq-入力)
  - [2.8 非標準・複合・接尾辞付きコールサイン](#28-非標準複合接尾辞付きコールサイン)
- [3. プロトコル](#3-プロトコル)
  - [3.1 プロトコル毎の汎用 vs 専用](#31-プロトコル毎の汎用-vs-専用)
  - [3.2 諸元](#32-諸元)
  - [3.3 プロトコル別の注記](#33-プロトコル別の注記)
  - [3.4 デコード戦略](#34-デコード戦略)
- [4. モジュールとクレートの地図](#4-モジュールとクレートの地図)
- [5. `Protocol` トレイト階層](#5-protocol-トレイト階層)
- [6. engine プリミティブ](#6-engine-プリミティブ)
- [7. Feature フラグ](#7-feature-フラグ)
- [8. ランタイムレジストリと trait 面の検証](#8-ランタイムレジストリと-trait-面の検証)
- [ライセンス](#ライセンス)

---

## 1. クイックスタート

```toml
[dependencies]
mfsk-core = { version = "0.18", features = ["ft8", "ft4", "wspr"] }
```

必要なプロトコル feature だけを入れる。以下の例は説明のために複数を
有効にしている。

**FT8 スロットをデコードする。** メッセージをエンコードしてから復号する
（`use mfsk_core::prelude::*;` がアプリケーション向けの import、[§4](#4-モジュールとクレートの地図)）:

```rust
use mfsk_core::ft8::Ft8;
use mfsk_core::prelude::*;

// 1. メッセージをエンコードして合成し、15 秒スロットに詰める。
let tx = encode(Mode::Ft8, "CQ JA1ABC PM95").unwrap();
let frame = tx.synthesize_i16(&TxAudio::new(12_000, /* freq */ 1500.0), /* amp */ 20_000);

let mut audio = vec![0i16; 180_000]; // 15 s @ 12 kHz
let start = tx.tx_buffer_start(12_000); // このモードのバッファの置き場所。FT8 は 6000
for (i, &s) in frame.iter().enumerate() {
    if start + i < audio.len() { audio[start + i] = s; }
}

// 2. デコードする。モードごとにデコーダを 1 つ持つ。パラメータブロックは
// WSJT-X のもの（帯域・depth・自局…）で、`with_defaults()` は
// WSJT-X の GUI が起動時に持つブロックから始める。
let mut decoder = Decoder::<Ft8>::with_defaults();
let result = decoder.decode(&SlotInput::i16(&audio));
assert!(!result.rows.is_empty(), "roundtrip must decode");
for row in &result.rows {
    let d = &row.decoded;
    println!("{:7.1} Hz  dt={:+.2} s  SNR={:+.0} dB  {}",
             d.freq_hz, d.dt_sec, d.snr_db, d.text);
}
```

実音声は、名目開始位置から始まる 12 kHz の 1 周期として届く。他のサンプルレートは
`engine::dsp::resample` で変換する。`SlotInput` は `&[i16]` と `&[f32]` を取る。
`Decoder` は周期をまたいで持ち続けること。コールサインのハッシュ表はそこにある
（[§2.1](#21-decoderp)）。帯域を指定してモードの他の既定値を保つには、既定値から始める:
`Decoder::<Ft8>::new(mfsk_core::decoder::default_params(Mode::Ft8).band(100.0, 3_000.0))`。
`DecodeParams::for_band` は構造体自身の既定値に帯域だけを載せたもので、モードの既定値ではない（AP モードは `Full`、
FT8 の既定は `Off`。[§2.2](#22-decodeparams-と-depth)）。

`Decoder::<Ft8>` はコンパイル時に型の決まるデコーダで、各行にモード固有の結果を持ち、`Extras` を持つ。モードを
実行時に選ぶアプリ（モードのメニュー）は代わりに `AnyDecoder` を持つ。`AnyDecoder::with_defaults(Mode::Ft8)` は
同じデコーダを 1 つの型の後ろに置いたもので、行は `Row<()>` になる（README のクイックスタート。[§2.1](#21-decoderp)）。

**送信。** `encoder::encode` は、受信側の `AnyDecoder` に対する送信側である。モードは値
（`registry::Mode`）、テキストは WSJT-X の Tx ボックスに出るままのメッセージで、結果はチャンネル
シンボルと受信側が表示するはずの文面を持つ。ハッシュになるコール（`<W9XYZ>`）は
`hashed_calls` で返るので `Decoder::learn_callsign` に渡す。そのモードが送れないテキストは
`EncodeError` になる。`Encoded::synthesize` は指定したサンプルレートの `f32` 音声、
`synthesize_i16` は 16 ビットを返す。
`Encoded` は `mode()`、`tones()`、`text()`、`hashed_calls()` で読む。トーンは常に `encode` がそのモード用に作ったものなので、
合成に誤ったトーンが渡ることはなく、サンプルレートもエラーにならない（モードに対して低すぎるレートでは崩れた音声、0 Hz では空になる。
メモリはレート × フレーム長に比例し、FST4-1800 を 192 kHz で合成すると約 1.4 GB になる。#700）。
モードが持つメッセージ形式はすべて送れ、`EncodeError::Unsupported` を返すモードは無い: WSPR の type 1、2、3
（`CALL GRID4 DBM`、`PFX/CALL DBM` または `CALL/SFX DBM`、`<CALL> GRID6 DBM`。複合コールの局は type 2 と
type 3 を交互に送るが、その順序は WSJT-X の GUI と同じくアプリケーション側の仕事である。電力は WSPR が送る値に
丸められ、`wspr_pack_message` と同じく 38 dBm は 37 として送られる）と、JT9 / JT65 の標準メッセージ・複合コール・
自由文（13 文字）。C ABI にも同じ呼び出し `mfsk_encode` / `mfsk_encode_info` がある（`BINDINGS.md` §2.6）。

```rust
use mfsk_core::prelude::*;

let tx = encode(Mode::Ft8, "CQ JA1ABC PM95").unwrap();
assert_eq!(tx.tones().len(), 79);
let audio = tx.synthesize(&TxAudio::new(12_000, 1500.0));
assert_eq!(audio.len(), tx.synth_len(12_000));
```

`engine::tx`（`message_to_tones::<P>`、`synthesize::<P>`）はプロトコル実装者の経路で、`encode` が各モードで
呼ぶのもこれである。プロトコルを実装するとき、または `encode` が隠す段が必要なときに使う。

### 1.1 使い方の場面ごとに: デコーダは持ち続けるもの

0.13 より前、デコードは関数呼び出しだった。音声を渡せば行が返り、周期をまたいで残すべきもの
（コールサインのハッシュ表、前の周期のデコード結果、Q65 の平均）は呼び出し側が持ち、毎回
渡し直していた。0.13 のデコーダは、一度作って持ち続けるオブジェクトである。WSJT-X が
セッションの間モードごとに 1 つのデコーダを動かし続けるのと同じである。設定は WSJT-X の
GUI と同じく周期の合間に変え、WSJT-X が覚えていることをデコーダが覚えている。以下は
よくある使い方と、それぞれ API がその形になっている理由である。例が従うルールは
[§2](#2-デコード-api) の冒頭にまとめてある。

**ライブ受信: デコーダを持ち続け、周期に番号を付ける。** API はこの使い方を中心に
作られている。デコーダは一度だけ作り、周期が終わるたびに渡し、周期には UTC の格子上の
番号（`t / T`）を付ける。番号は、どの周期が連続しているかをデコーダに伝える。FT8 の a7 と
各モードの平均化にはこの番号が必要になる。コールサイン表はデコーダの中にあるので、ある周期で聞いた
コールが、次の周期のハッシュ化された `<...>` を解決する:

```rust
use mfsk_core::ft8::Ft8;
use mfsk_core::prelude::*;

/// FT8 フレームを 1 つ含む 15 秒の周期。受信機が渡すものと同じ形。
fn period(text: &str) -> Vec<i16> {
    let tx = encode(Mode::Ft8, text).unwrap();
    let frame = tx.synthesize_i16(&TxAudio::new(12_000, 1_500.0), 20_000);
    let mut audio = vec![0i16; 180_000];
    audio[6_000..6_000 + frame.len()].copy_from_slice(&frame);
    audio
}

// 一度だけ作り、セッションの間ずっと持つ。
let mut rx = Decoder::<Ft8>::with_defaults();

// 周期 0: JA1ABC が CQ を出す。デコーダがそのコールを覚える。
let p0 = period("CQ JA1ABC PM95");
rx.decode(&SlotInput::i16(&p0).period(0));

// 周期 1: JA1ABC を 12 ビットのハッシュでしか名乗らない応答。
let p1 = period("<JA1ABC> JL1NIE/1 RR73");
let heard = rx.decode(&SlotInput::i16(&p1).period(1)).rows;
assert!(heard.iter().any(|r| r.decoded.text.contains("<JA1ABC>")));

// 同じ音声を、周期 0 を聞いていないデコーダに通すと解決できない。
let mut fresh = Decoder::<Ft8>::with_defaults();
let blind = fresh.decode(&SlotInput::i16(&p1).period(1)).rows;
assert!(blind.iter().all(|r| !r.decoded.text.contains("<JA1ABC>")));
```

*理由:* これは `jt9` のプロセスがしていることで、状態を本家と同じ場所に置けば、
呼び出し側がそれを失くしたり取り違えたりできない。0.12 では呼び出し側がみな表を
持ち回り、このクレート自身の IQ 受信器は `<...>` を一度も解決できなかった（0.12.0 は
それで yank された）。

**QSO を進める: 運用者が知っていることをデコーダに伝える。** 自局のコール、相手局、
QSO がどこまで進んだかは、GUI が埋めるのと同じくパラメータブロックに入れる。デコーダは
本家の表に従い、そこから a-priori の仮説を作る。レポートを待っている間は
`MyCall DxCall ???`、こちらがレポートを送った後は `... RRR` / `73` / `RR73` である。
周期の合間に `params_mut()` で書き換えれば、それ以外はデコーダが保持する。

```rust
use mfsk_core::decoder::{
    ApMode, DecodeParams, Decoder, QsoContext, QsoProgress, SlotInput,
};
use mfsk_core::ft8::Ft8;

let mut rx = Decoder::<Ft8>::new(
    DecodeParams::for_band((200.0, 4_000.0))
        .station("JL1NIE", "PM95") // MyCall、MyGrid
        .rx_freq(1_500.0)          // 相手局がいる周波数
        .tx_freq(1_500.0)          // 自局が送信する周波数
        .ap(ApMode::Full),         // 「Enable AP」
);
let period = vec![0i16; 180_000]; // 無線機からの 1 周期

// JA1ABC の CQ に応答した。
rx.params_mut().qso = QsoContext::new("JA1ABC", "PM95", QsoProgress::Replying);
rx.decode(&SlotInput::i16(&period).period(100));

// 次の周期: レポートを送ったので、RRR / 73 / RR73 を待つ。
rx.params_mut().qso.progress = QsoProgress::RogerReport;
rx.decode(&SlotInput::i16(&period).period(101));
```

*理由:* これが、待っている弱い応答を WSJT-X が拾う仕組みである。QSO の文脈を設定すると、
FT8 の弱い応答は 30 回中 20 回デコードされ、AP 無しでは 30 回中 0 回だった。`station` を
設定するまでは何も動かない。また FT8 の既定は、GUI の「Enable AP」の初期状態と同じく
AP オフである。

**複数のバンドやモードを同時に: それぞれにデコーダを 1 つ。** スキマーや、FT8 と FT4 を
同時に見る受信機は、チャンネルごとにデコーダを持つ。`AnyDecoder` は実行時にモードを選び、
デコーダは `Send` なので、それぞれを別のスレッドで動かせる:

```rust
use mfsk_core::Mode;
use mfsk_core::decoder::AnyDecoder;

let channels = [Mode::Ft8, Mode::Ft4];
let workers: Vec<_> = channels
    .into_iter()
    .map(|mode| {
        std::thread::spawn(move || {
            let mut rx = AnyDecoder::with_defaults(mode);
            let slot = vec![0i16; mode.meta().slot_samples_12k as usize];
            rx.decode_i16(&slot, Some(0)).rows.len()
        })
    })
    .collect();
for w in workers {
    w.join().unwrap();
}
```

*理由:* WSJT-X を 2 つ動かせば表は 2 つあり、デコーダ 2 つも同じである。20 m で聞いた
コールが 40 m のハッシュを解決することはなく、2 つのスレッドが 1 つの表を取り合うことも
ない。新しいチャンネルに先に覚えさせたいコールは `learn_callsign` で入れる。

**締め切り: 間に合う範囲でデコードする。** ライブラリは時計を読まない。続けるかどうかを
答える関数を渡すと、候補の合間にそれが呼ばれる。締め切りで探索が打ち切られたかは、
結果の報告で分かる:

```rust
use std::time::{Duration, Instant};
use mfsk_core::decoder::{Decoder, SlotInput};
use mfsk_core::ft8::Ft8;

let mut rx = Decoder::<Ft8>::with_defaults();
let period = vec![0i16; 180_000];
let deadline = Instant::now() + Duration::from_millis(500);
let keep_going = || Instant::now() < deadline;

let result = rx.decode(&SlotInput::i16(&period).budget(&keep_going));
if result.budget.exhausted {
    println!("打ち切り: 候補 {} 件をスキップ", result.budget.candidates_skipped);
}
```

*理由:* 同じコードがデスクトップ、wasm、MCU で動き、その 3 つは時計が違う。また
プロセスがスロットの途中で止められることもある。全モードが候補ごとに 1 回これを
問い合わせる（[§2.3](#23-早期デコードと計算予算)）。

**見つかった行をすぐ画面に出す。** `decode_with` は、行がデコードされるたびにすぐ
コールバックに渡し、最後に全部をまとめて返す:

```rust
use mfsk_core::decoder::{Decoder, SlotInput};
use mfsk_core::ft8::Ft8;

let mut rx = Decoder::<Ft8>::with_defaults();
let period = vec![0i16; 180_000];
let all = rx.decode_with(&SlotInput::i16(&period).period(7), &|row| {
    println!("{:+.1} s {:6.0} Hz  {}", row.decoded.dt_sec, row.decoded.freq_hz, row.decoded.text);
});
println!("この周期で {} 行", all.rows.len());
```

*理由:* FT8 の深い探索には時間がかかり、GUI はその全部を待つべきではない。配信の順序と
重複除去の約束は [`STREAMING.md`](STREAMING.md) にある。

**GUI と違う探索をする。** `Depth` は、WSJT-X の Fast・Normal・Deep と同じ探索を与える。
それ以外（マイコンの計算量に合わせる、計測で 1 つのつまみを固定する、0.12 の探索に
戻す）は、モードの `Tuning` extra で設定する。設定した項目だけが上書きされる:

```rust
use mfsk_core::decoder::{Decoder, Ft8Strategy};
use mfsk_core::ft8::Ft8;

let mut rx = Decoder::<Ft8>::with_defaults();
let tuning = &mut rx.extras_mut().tuning;
tuning.sync_min = Some(0.8); // 0.12 の FT8 の探索: 低い sync の下限、
tuning.max_cand = Some(60); // 少ない候補数、
tuning.strategy = Some(Ft8Strategy::SinglePass); // 1 パスで引き算なし
```

*理由:* WSJT-X がすることは `DecodeParams` にあり、このクレートが足したものは `Extras` に
ある。そのため、WSJT-X のものではない設定は、コードの上でもそれと分かる。

**別のサンプルレートの音声。** デコーダは `jt9` と同じく 12 kHz の音声を受け取る。
他のレートは `engine::dsp::resample::resample_to_12k`（とその `f32` 版・ストリーム版）で
変換する。12 kHz より上では、6 kHz より上の成分が帯域に折り返さないよう、まず元のレートで
低域通過フィルタを通す。48 kHz では WSJT-X 自身のフィルタ、つまり `Detector.cpp` が
サウンドカードの音声に通す 49 タップの `fil4` を使い、他のレートでは同じ仕様で作った
低域通過フィルタを使う。その後で線形補間する。0.13.0 まではフィルタが無く、48 kHz は
単に間引かれていた。全帯域に雑音がある入力（マイクや雑音の多いサウンドカード）では、
FT8 で約 6 dB 損をしていた（#576）。

```rust
use mfsk_core::engine::dsp::resample::resample_to_12k;

let at_48k = vec![0i16; 48_000 * 15]; // 48 kHz のサウンドカードからの 15 秒
let at_12k = resample_to_12k(&at_48k, 48_000);
assert_eq!(at_12k.len(), 180_000);
```

**録音ファイル 1 つ: デコーダ 1 つと呼び出し 1 回。** ファイルはライブ受信の特殊な場合で、
上のクイックスタートのとおり `Decoder::new(params)` と `decode` 1 回である。一発用の別の
API は無い。一発の呼び出しにしかできないことが無いからである。

周期は名目開始位置から始まる周期全体である。それより短いバッファも長いバッファも受け付け
（`tests/decoder_input_length.rs` は全モードを空のバッファから 1.5 周期まで流す）、短いものは
含まれている分だけを返す。0.13.0 までは、FT8 や FT4 のフレームより短いバッファで panic する
ことがあった（#567）。

### 1.2 0.12 からの移行

0.13 はデコード API を拡張したのではなく、置き換えた。ファミリごとのリクエストビルダーは
無くなり、WSJT-X 自身のパラメータブロックで動く、モードごとに 1 つのデコーダがその代わりに
なった（[§2](#2-デコード-api)）。0.12.0 は yank 済みで、0.12.1 は無い。なぜこの形にしたのか、
そのために何を手放したのかは
[`DESIGN_RATIONALE.md` §4](../notes/DESIGN_RATIONALE.md#4-the-decode-api-is-jt9s-shape)
にある。

**変わるのはコードだけでなく結果も。** 既定値が WSJT-X の GUI のものになった
（[§2.2](#22-decodeparams-と-depth)）ので、オプションを何も設定しない同じ音声でも、
同じ結果は返らない:

| | 0.12 | 0.13 | 測定 |
|---|---|---|---|
| FT8 の探索 | sync 0.8、候補 60 | `Depth::Deep`: sync 1.3、候補 1000、`SicEarly` | `qso3_busy.wav` で `jt9 -8 -d 3` と同じ 21 メッセージ。本家との比較で `jt9` の 3.8〜4.0 倍の速度（[`BENCHMARKS.md`](../notes/BENCHMARKS.md)） |
| 帯域 | 100〜3000 Hz | FT8 / FT4 は 200〜4000 Hz、FST4 は 600〜1400 Hz | — |
| AP | ヒントがあれば常にオン | FT8 と JT65 はオフ（「Enable AP」の初期状態と同じ）。`station` を設定すれば QSO 文脈 AP | FT8 の弱い応答: AP オフで 30 中 0、オンで 30 中 20 をデコード |
| JT9 / JT65 | 無音から全ゼロの符号語（`000AAA 000AAA RA90`）が返っていた | 本家と同じく捨てる | — |
| WSPR | `wsprd` に近い | `wsprd` 自身の数値 | WSJT-X のゴールデンで、計測用に改造した `wsprd` と SNR が 0.02 dB 以内、DT は小数 3 桁まで一致 |

0.12 の探索を保ちたければ、フレーム系の `Tuning` extra を設定する
（[§2.5](#25-extras-と-decoder-の外にあるプロトコル)）。QSO 無しで AP を使いたければ、
`station` か `ap_hint` extra を設定する。

**コード。** 0.12 の呼び出し側が変更すべきこと（全一覧は `CHANGELOG.md` の
`## 0.13.0`）:

| 領域 | 0.12 | 0.13 |
|---|---|---|
| デコード入口、FT8 / FT4 / FST4 | `msg::decode_request::DecodeRequest<P>` / `SniperRequest<P>` とそのビルダー | `Decoder::<P>::new(DecodeParams)` ＋ `decode(&SlotInput)`。オプションは `P::Extras`。リクエスト型は `pub(crate)`（`internal-testing` で `mfsk_core::__internal` から再エクスポートする） |
| デコード入口、WSPR / JT9 / JT65 / Q65 | `wspr::`、`jt9::`、`jt65::`、`q65::DecodeRequest`。Q65 の `SniperRequest`、`MultiPeriodRequest` | 同じ `Decoder<P>`。広帯域リクエストは `pub(crate)`。`SniperRequest`（既知の位置でのデコード）は非推奨: `wspr::`、`jt9::`、`jt65::`、`q65::decode_candidate`、[§2.5](#25-extras-と-decoder-の外にあるプロトコル)。Q65 の平均は `averaging` ＋ `SlotInput::period` |
| オプション | リクエストごとのビルダーメソッド（`.osd()`、`.strictness()`、`.eq_mode()`、`.ap_hint()`、`.sic_*()`、`.contest()`、`.tx_freq()`…） | `DecodeParams`（WSJT-X のブロック: 帯域、`rx_freq_hz`、`tx_freq_hz`、`depth`、`station`、`qso`、`ap`、`contest`、`eme_delay`…）とモード別の `Extras`（`Tuning`、`ap_hint`、`eq`、`filter`、`a7`、`sniper`、`noise_blanker`、Q65 のもの） |
| 周期をまたぐ状態 | `.previous_cycle()`、`.hash_table(Arc)`、WSPR の `.table(&mut)` / `.confirmed()`、`MultiPeriodRequest` | デコーダの状態: `Decoder::clear()`、`learn_callsign`、`unpack77`。ハッシュ表はデコーダごとで、共有されない |
| `wsjtx_depth` | `WsjtxDepth::{D1, D2, D3}` を取る FT8 のコンストラクタ | `DecodeParams::depth`、`Depth::{Fast, Normal, Deep}`: モードごとに、`ndepth` と同様に**探索設定の全てを決める** |
| 既定値 | FT8 は sync 0.8 / 候補 60、ヒントがあれば AP オン、帯域 100〜3000 | depth のもの: `Deep`（FT8 は sync 1.3、候補 1000）、FT8 と JT65 は AP オフ、FT8 / FT4 は帯域 200〜4000、FST4 は 600〜1400（`default_params`） |
| AP | 自由形式の `ApHint` だけ（QSO のコードワードを持つのは Q65 のみ） | FT8・FT4・FST4 は `station` ＋ `qso` ＋ `ap` と本家の `naptypes` による QSO 文脈 AP。`ApHint` は `ap_hint` extra として残る |
| JT9 / JT65 | 全ゼロの符号語を報告していた | 報告しない |
| 戻り値 | `DecodeOutcome { results, fft_cache, budget }` | `SlotResult { rows: Vec<Row { decoded, detail, native }>, budget }`。`fft_cache` は無い |
| ストリーミング | 各リクエストの `.on_result(cb)` | `Decoder::decode_with(&slot, on_row)`。行はデコーダの表で解決済み |
| 予算 | `.budget(check)` | `SlotInput::budget(check)` |
| 音声 | `&[i16]`（フレーム系）、`&[f32]`（それ以外） | 全モードで `SlotInput::i16` / `SlotInput::f32` |
| 実行時のモード | `iq::IqMode` | `registry::Mode` と `AnyDecoder` |
| IQ | `IqReceiver` は凍結した既定値で `push_*` の中でデコードし、`on_decode`、`set_time_anchor`、`IqDecode` 行を持っていた | プル型: `push_*(.., &mut Vec<CompletedSlot>)`、`set_time(utc_ns, at_sample)` → `ClockChange`、`retune` → `RetuneReport`。デコードはチャンネルごとの `AnyDecoder` で行う |
| 時刻 | 受信器ごとのスロット算術 | `slotgrid::{SlotGrid, SampleClock, SlotCutter}` |

**無くなったもの、と代わりの方法。**

| 0.12 | 代わり |
|---|---|
| `.hash_table(Arc)` — 複数のリクエストで共有する 1 つの表 | デコーダごとに自分の表を持つ（本家のプロセスごとと同じ）。同じモードの 2 チャンネルは別々に学習する。`learn_callsign` で種を入れられる |
| `.previous_cycle()`、`MultiPeriodRequest` — 呼び出しごとに渡す状態 | デコーダが保持する。どれが連続した周期かが分かるよう、`SlotInput::period` で周期に番号を付ける |
| `.known(list)` — 前のパスで既にデコードした信号を、探索の前に引き算する | 対応するものは無い。一度デコードしたスロットへの 2 回目のパス（WebFT8 の 2 段デコード）は API に含まれない。本家での形は早期デコードで、[#572](https://github.com/jl1nie/mfsk-core/issues/572) |
| `.message_filter(closure)` / `.also_accept(closure)` | `MessageFilter::Only(f)` / `AlsoAccept(f)`。`f` は関数ポインタで、extras が `Clone + 'static` のままでいられるようにしている。何も取り込まないクロージャは変換される。データが要る判定は `static` から読む（[§2.6](#26-メッセージの受理)） |
| `.fft_cache()` / 結果の `fft_cache` — 2 回目のパスに渡すスロットの FFT | 対応するものは無い。理由は `.known()` と同じ |
| `wsjtx_depth(WsjtxDepth::D1…D3)` | `DecodeParams` の `Depth::Fast` / `Normal` / `Deep`。全モードに効く |

0.12 の合成 API（`engine::tx`）、公称開始位置からの `dt_sec`、`engine::search` は変わらない。

---

### 1.3 0.13 からの移行

0.14 は 0.13 のデコード API をそのまま保つ。`Decoder<P>`、`DecodeParams`、モード別の
`Extras`、`SlotInput` は同じ場所にあり、それらを `Default` とフィールド代入で組み立てる
呼び出し側は、たいていそのまま再コンパイルできる。壊れるのはもっと狭い範囲で、
`#[non_exhaustive]` が付いた型（ほとんどの呼び出し側が出会うのはこれ）、`Option` になった
`RowDetail` の 3 フィールド、プロトコル実装者が書くトレイト、いくつかの低レベルな `fec` と
`jt9` の関数、および API の整理（`ft8` の 4 つのパス、3 つの名前、`AnySlotResult`、計測カウンタ）で、
後述の「改名・移動・変更」に挙げる。全一覧は `CHANGELOG.md` の `## 0.14.0`、設計は
`docs/notes/API_0_14_DESIGN.md`。

**結果が変わるもの。** どれもコードの変更は要らない:

| | 0.13 | 0.14 | 測定 |
|---|---|---|---|
| FT8 / FT4 のもっともらしさ判定 | プレフィックスが 82 項目の ITU 表に無いコールサインと、`A5A`（ブータン）を無条件に拒否していた | 文法の検査だけ（`ft8b.f90` と同じ） | 2024-06-20 以降に PSK Reporter で FT4/FT8 として報告された 100 303 のコールサインのうち 13 を拒否していた。すべて特別局（`J42A`、`U5WAR`、…）。ほかに動いたものは無い（tier C、混雑バンドのコーパス、FT4 の雑音スロット 3 000）（[#612](https://github.com/jl1nie/mfsk-core/issues/612)） |
| OSD（FT8、FT4、FST4） | `osd174_91.f90` / `osd240_101.f90` と一致しない 2 つの移植 | 1 つ、行ごとの移植 | 行は同じ。FT8 の `hard_errors` と `pass` が動く（`K1BZM DK8NE` は `jt9` と同じ 18 hard errors になった）。tier C は ±0.2 dB 以内。`Deep` の `qso3_busy` は 570 → 504 ms、FST4-60 のゴールデンは 951 → 597 ms（[#417](https://github.com/jl1nie/mfsk-core/issues/417)） |
| 既知の搬送波での JT9（`jt9::SniperRequest`） | ビン以下のずれを補正しない | `SymbolFft::mixed` で補正する | ビンの半分ずれた搬送波で最大約 3.9 dB 失っていた。JT65 と WSPR の変化は 100 万分の 1（tier C は +0.00 dB）（[#424](https://github.com/jl1nie/mfsk-core/issues/424)） |
| `SlotInput::budget` | FT8・FT4・FST4 だけが守っていた。FT8 の `SicEarly` はチェックポイントの間で何も確認しなかった | 全モードが候補ごとに 1 回確認し、`exhausted` を立てる。`SicEarly` は行ごとに確認する | `SicEarly` に 300 ms の予算を与えると 641 ms 走っていた。今は 304 ms（[#593](https://github.com/jl1nie/mfsk-core/issues/593)、[#587](https://github.com/jl1nie/mfsk-core/issues/587)） |
| `RowDetail::sync_score` / `sync_cv` / `hard_errors` | WSPR、JT9、JT65、Q65 は `0`、FT8 の a7 / a8 は仮の値 | それらでは `None`、モードが測る場合は `Some` | —（[#594](https://github.com/jl1nie/mfsk-core/issues/594)） |
| `RowDetail::info` | FT8、FT4、FST4 のみ | 全モード（WSPR 50 ビット、JT9 / JT65 72、Q65 77） | 同じ文面の JT65 の 2 行が 1 行扱いされなくなった（[#592](https://github.com/jl1nie/mfsk-core/issues/592)） |
| `wasm32-unknown-unknown` での `Decoder<Wspr>` と MSK144 | どんな入力でも panic した（`Instant::now`） | デコードする | CI がこのターゲットで全モードをデコードするようになった（[#583](https://github.com/jl1nie/mfsk-core/issues/583)） |
| BP のチェックノード逆関数（FT8、FT4、FST4、MSK144） | `atanh` を ±4.6 で打ち切り | WSJT-X の区分線形 `platanh`（`lib/platanh.f90`。WSJT-X の BP はすべてこれを呼ぶ） | FT8 を 1 セル 100 試行で: 2561 対 2559 復号、交点は 0.04 dB 以内、どちらも余分な復号なし。他のスイートは雑音の範囲。一部の行で `hard_errors` と `pass` が動く（53 のデコードスナップショットのうち 22）が、メッセージとその順序は動かない（[#658](https://github.com/jl1nie/mfsk-core/issues/658)） |
| `unpack77`: WSJT-X の `callok` が拒否するコール | デコードされた（`AB1`、`FN4`、先頭が `Q`、コールや `CQ` の語の中の空白） | デコードされない: `unpack77` は `None` を返す（rc1 の `ok = .false.`、`packjt77.f90:1013-1096`、`:2438-2485`） | `pack77_wspr` も、したがって FST4W の送信も、そのコールを拒否する。JTTY は検査しない文面を保つ。ゴールデンの期待値は動いていない |
| `pack77`、`pack77_type1`、`pack77_type4`、`pack28`、`pack77_free_text`（および C ABI の `mfsk_encode_ft8` / `_ft4` / `_fst4s60`、`mfsk_pack77*`） | 各自のパッカー：方向指定 CQ（`CQ DX`）が左詰め、type 4 の `CQ` のハッシュが 0、`CQ`＋レポート・`CQ 12`・`Q` 始まりのコール・標準コールの type 4 を受理、`+50`・`<hash>`・`/R` コール・小文字・空文字列は拒否 | rc1 のビット（`pack77_message` のコード。`packjt77.f90:527-627`、`pack28_core` `:882-1001`）。rc1 が拒否するものは `None`。`pack77_type4` は常にハッシュが先（`iflip = 0`） | `tests/pack77_forms.rs` を rc1 の 2 163 行フィクスチャに対して実行：修正前は 18 クラス・177 件の不一致、現在は 0。通常の CQ・レポート・RR73 は変化なし |
| `unpack77`: テレメトリ（type 0.5） | 先頭のゼロを落として表示 | 16 進 18 桁すべて（`3z6.6`、`packjt77.f90:1640`） | — |
| `unpack77`: 28 ビットのフィールドが 532444 以上（範囲外の `CQ` トークン） | `<?>` | `<...>`（hash22、`packjt77.f90:283`） | — |
| JT9 / JT65: 自由文と複合コール | `Jt72Message::Unsupported`: 行は捨てられた（JT9）か `<unsupported …>` と表示された（JT65） | `jt9` と同じ形で表示（`Jt72Message::Compound`、`FreeText`、`packjt.f90:537-741`）。フィルタは本家と同じ: JT9 は `000AAA`（`jt9fano.f90:87-88`）、JT65 は `000AAA` と `0L6MWK` のバースト（`decode65b.f90:27-28`） | rc1 自身の `packmsg` / `unpackmsg`、7 651 行。JT65（4/5）と JT9（7/7）のゴールデンは同一で extra 0: 参照結果にそのようなメッセージは無い |
| WSPR の文面 | Type 3 のコールはハッシュのまま `<#hhhhh>` と表示。`unpackcall` / `unpackpfx` は近似で、一部のコールが捨てられた | `wsprd` が表示するとおり（`wsprd_utils.c:324-405`、`unpk_`）: 聞いていない Type 3 のコールは `<...>`、デコーダが聞いていれば `<CALL>`（`WsprResult::hashed_call`）。`PFX/CALL` は `wsprd` の書き方。`unpackcall` は厳密で、捨てられていた一部のコールがデコードされる | rc1 自身の `unpk_`、26 046 行。WSPR のゴールデンは 9/9、extra 0、文面と freq / dt / snr は同一。差異は 1 つ: `ntype == 63` は `None`（`unpk_` は空のメッセージを表示する）。0.16 からフィクスチャは beta6 の `unpk_` で、こちらも拒否する（#727） |
| FT8 のシンボルのスケーリングと `nsync` 判定 | `* (1/1000)`。`nsync` は粗いスペクトログラムで数え直していた | `/ 1e3` と精製後のスペクトル（`ft8b.f90` と同じ） | 動いた群は無い。判定が変わったのは tier-A/B 全体で 1 候補（[#423](https://github.com/jl1nie/mfsk-core/issues/423)） |

**コード。**

| 領域 | 0.13 | 0.14 |
|---|---|---|
| 公開 struct の構築、公開 enum の `match` | struct リテラル、`..Default::default()`、網羅的な `match` | `#[non_exhaustive]`: `Default` と代入、新しいコンストラクタ、`_` の腕（下記） |
| `RowDetail::{sync_score, sync_cv, hard_errors}` | `f32`、`f32`、`u32` | `Option<…>`。`detail.sync_score.unwrap_or(0.0)` で従来どおり読めるが、`None` は「そのモードにはその値が無い」という意味になった |
| 早期の行 | 無い。`decode` は周期の終わりに返る | その時点までの周期を渡す `Decoder::decode_prefix` / `decode_prefix_with`（[§2.3](#23-早期デコードと計算予算)）。いつ呼ぶかは `Decoder::prefix_points()`、そこで切るのは `ChannelSpec::from(&decoder)`（`add_channel`、`update_channel`） |
| 返された行とストリームされた行の対応付け | 文面と周波数で | `RowDetail::delivery`。デコーダがどちらの契約で動くかは `AnyDecoder::delivery_is_exact()`（[§2.4](#24-ストリーミング配信)） |
| `ModulationParams` の実装 | `NFFT_PER_SYMBOL_FACTOR`、`NSTEP_PER_SYMBOL`、`NDOWN`、`SYMBOL_DT`、`N_SYMBOLS`、`TONE_SPACING_HZ` をすべて書く | 最初の 3 つは `SyncFrontEnd: Protocol` に移った。これを実装するのは `engine::sync` か汎用パイプラインでデコードするプロトコルだけ（そうでなければコンパイルエラー）。`SYMBOL_DT` と `N_SYMBOLS` は既定値がある。トーンが変調指数の間隔で並ぶモードでは `TONE_SPACING_HZ = tone_spacing_hz(GFSK_HMOD, NSPS)`（[§5](#5-protocol-トレイト階層)） |
| 行のコールサインハッシュ | 持たない | `Decoded::hash22: Option<u32>`。FST4W の `<...>` の行に設定される。FST4W の行は `(text, hash22)` で重複排除（[§3.3](#33-プロトコルごとの注記)） |
| `msg::wsjt77::is_plausible_callsign` | ITU のプレフィックス表を見ていた | 残っており、`is_valid_callsign` と同じになった（コードの変更は不要。結果の表を参照） |
| `msg::jt72::Jt72Message` | `Standard { call1, call2, grid_or_report }` と `Unsupported { nc1, nc2, ng }` | `Standard { .. }`、`Compound(String)`（付加プレフィックス・サフィックス、プレフィックスの位置として読まれるグリッド）、`FreeText(String)`。本家はあらゆるビットパターンを表示できるので `Unsupported` は無い。`Display` は本家の文面。`match` には新しい 2 つの variant の腕が要る |
| `encoder::EncodeError` | `Message { mode, reason }`、`Unsupported { mode, what }` | `Wspr { mode, reason: WsprPackError }` と `Jt72 { mode, reason: Jt72PackError }` が加わる（`msg::jt72::pack_message` が拒否するのは ASCII 以外の文字だけ）。`#[non_exhaustive]` なので `_` の腕で足りる。`Unsupported` は型に残るが、どのモードも返さない |
| `encoder::encode` での WSPR の電力 | WSPR の集合に無い電力は拒否された | 0..60 に切り詰め、WSPR が送る最も近い値に丸める（38 → 37）。`wspr_pack_message` と同じ。数値でない電力は `WsprPackError::BadPower` |
| `WsprMessage` の文面 | `Display` は Type 3 のコールを `<#hhhhh>` と表示した | `WsprMessage::render(resolved)` が `wsprd` の文面（`Some` なら `<CALL>`、`None` なら `<...>`）。`Display` は `render(None)`。`WsprResult::to_decoded()` は `WsprResult::hashed_call` を渡す。`WsprCallsignTable::resolve(hash)` で Type 3 のハッシュを引ける |

**無くなったもの、と代わりの方法。**

| 0.13 | 代わり |
|---|---|
| `fec::ldpc::osd_decode(llr)`、`osd_decode_npre1(llr)`、`osd_decode_npre1_masked(llr, mask)` | `fec::ldpc::osd174_91(llr, NDEEP2_174_91, mask)`。深さは `fec::ldpc::osd_npre` から。本家の `ndeep = 2` |
| `osd_decode_npre1_npre2(llr)` | `osd174_91(llr, NDEEP3_174_91, mask)`。`ndeep = 3` |
| `osd_decode_deep(llr, ndeep, verify)`、`osd_decode_npre_generic::<P>(…)` | `fec::ldpc::osd_npre::osd_npre::<P>(llr, depth, partial_crc, ap_mask, verify)`。結果は削除した移植と意図的に異なる。本家と一致しなかったのがそれらの方である |
| `osd_decode_deep4` | 対応するものは無い。本家のより深い設定（`nord = 2`）は移植していない |
| `jt9::baseband`（`mix_to_baseband`、`NSPS_BB`） | 無い。呼び出し元が無く、`downsam9.f90` がすることもしていなかった。移植は `jt9::softsym` |

**改名・移動・変更（API の整理）**（`docs/notes/API_0_14_DESIGN.md`）:

| 0.13 | 0.14 |
|---|---|
| `ft8::message::X` | `msg::wsjt77::X`（`ft8` の移行用ファサードは無くなった） |
| `ft8::ldpc::X` | `fec::ldpc::X` |
| `ft8::resample::X` | `engine::dsp::resample::X` |
| `ft8::hash_table::X` | `msg::hash_table::X` |
| `ft8::llr::GenericLlrSet` | 削除。`engine::llr::LlrSet` の別名で、別物の `ft8::llr::LlrSet` と並んでいた |
| `uvpacket::Mode`（`uvpacket::puncture::Mode`） | `uvpacket::UvMode`（`registry::Mode` と衝突していた） |
| `msk144::decode::Depth` | `decoder::Depth`: 3 段階も既定値も同じ、`ndepth` 1/2/3（C の値は変わらない） |
| `jtty::testsig::Station` | `jtty::testsig::Transmission`（`decoder::Station` と衝突していた） |
| `wspr::instrument`、`fec::conv::fano::instrument`（プロセスグローバルな 22 個のカウンタ） | 新しい `instrument` feature があるときだけ存在する。`full` には含まれない。読むプログラム（WSPR のベンチマーク）は `mfsk-core/instrument` を有効にし、それ以外は何も要らない |
| `AnySlotResult { rows: Vec<Decoded>, details: Vec<RowDetail>, budget }` | `AnySlotResult = SlotResult<()>`: `rows: Vec<Row<()>>` なので `result.rows[i].decoded` と `.detail`。`details` は無い |
| `AnyDecoder::decode_with(slot, &dyn Fn(&Decoded, &RowDetail))`（と `decode_prefix_with`） | `on_row: OnRow<'_, ()>`、`Decoder<P>` と同じコールバック: `\|row: &Row<()>\| …`、`row.decoded`、`row.detail` |
| `AnyDecoder::wcalls() -> Result<Vec<String>, Unsupported>` | `Result<&[String], Unsupported>`: 借用。コピーは `.to_vec()` |
| `AnyDecoder::set_wcalls(..) -> Result<(), Unsupported>`（長すぎるリストが「非対応」と読めた） | `Result<(), WcallsError>`: `Unsupported(Unsupported)` か `TooManyCalls(TooManyCalls)`。どちらも `Display` + `Error`（後者は `fst4w` が要る）。C ABI は長すぎるリストに `MFSK_STATUS_INVALID_ARG` を返す |
| `registry::Mode` の判別値 | FST4 と FST4W のモードが WSPR の前に入った: `Mode::Wspr as u8` は 7 でなく 13（モードはキャストでなく variant、`Mode::ALL`、`meta().name` で指す。`CHANGELOG` 参照） |

追加（互換）: `encoder::{encode, encode_with, Encoded, EncodeOptions, TxAudio, EncodeError}`（[§1](#1-クイックスタート)）、
`msg::wsjt77::pack77_message`（WSJT-X のメッセージ全体の `pack77`）、`msg::wspr::pack_message`（`wspr_pack_message`: WSPR の type 1、2、3）、
`msg::jt72::pack_message`（`packmsg`: JT9 / JT65 の標準・複合コール・自由文）、`prelude`、`Decoder::decode_i16`、
`Decoder::set_ap_hint`、`AnyDecoder::extras()`、全公開型の `Debug` と全エラー型の `Display` + `Error`。

**`#[non_exhaustive]`。** 0.14 は、今後増えることが分かっている公開型に `#[non_exhaustive]` を付けた
（[#573](https://github.com/jl1nie/mfsk-core/issues/573)）。
破壊的変更を一度だけ入れることで、**増えること自体が破壊的変更でなくなる**。
本クレートの慣例では新プロトコルの追加はパッチレベルだが、それは `ProtocolId` に
variant を足すので、厳密にはこれまで毎回が破壊的変更だった。出力行や
`ProtocolMeta`、各モードの `Extras` にフィールドを足す場合も同じである。
とくに `Extras` は、WSJT-X のパラメータブロックの上に本ライブラリが足したものなので、
最も増えやすい。

呼び出し側への影響は 3 つある。

- **enum では** `match` に `_` の腕が必要になる。
- **struct では** リテラルで構築できなくなる（`..Default::default()` と、
  更新構文 `Foo { a, ..base }` を含む）。
- **struct では** 分割代入のパターンの末尾に `..` が要る:
  `let Row { decoded, detail, native } = row;` はコンパイルできなくなり、
  `let Row { decoded, .. } = row;` は通る。

フィールドの読み出しと、フィールドへの代入は従来どおり使える。

| 旧 | 新 |
|---|---|
| `Ft8Extras { tuning: t, ap_hint: h, ..Default::default() }` | `let mut e = Ft8Extras::default(); e.tuning = t; e.ap_hint = h;` |
| `Tuning { sync_min: Some(1.3), max_cand: Some(50), ..Default::default() }` | extras 経由で代入する: `e.tuning.sync_min = Some(1.3); e.tuning.max_cand = Some(50);` |
| `SearchTuning { max_candidates: Some(100), ..Default::default() }` | `e.search.max_candidates = Some(100);` |
| `Sniper { search_hz: 250.0 }` | `Sniper::new(250.0)` |
| `Station { call, grid }` | `Station::new("JL1NIE", "PM95")` |
| `QsoContext { his_call, his_grid, progress }` | `QsoContext::new("JA1ABC", "PM95", QsoProgress::Replying)` |
| `ApHint { call2: Some(dx), ..Default::default() }` | `ApHint::new().with_call2(dx)` — ビルダーは元からある |
| `ProtocolId`・`Contest`・`MessageFilter`・`Ft8Strategy`・`EqMode`・`DecodeStrictness`・`SyncScale`・`NoiseBlanker`・`Wsjt77Fields`・`Audio` の網羅 `match` | `_` の腕を足す |

付いた型は、出力行（`Decoded`、`Row`、`RowDetail`、`SlotResult`、
`AnySlotResult`、`Unsupported`、`BudgetReport`、各モードのネイティブ結果）、
レジストリのメタデータ（`ProtocolMeta`、`DecodeProfile`）、
探索のつまみ（`Tuning`、`SearchTuning`、`Sniper`、各 `*Extras`）、
パラメータブロックの `Station` / `QsoContext` / `Contest`、
および上に挙げたオプション enum である。

**網羅のままにした型と、その理由。** `ApMode`・`Depth`・`QsoProgress` は
`lft8apon` / `lapcqonly`、`ndepth`、`nQSOProgress` を写したもので、本家で
固定の集合である。しかも `mfsk-ffi` は `ApMode` を Rust → C に網羅 `match` で
写しており、これは「全 variant に C の値がある」というコンパイル時の保証になる。
variant を足せる自由より、そちらの方が価値が高い。`engine` と `fec` の
プリミティブ（`SubtractCfg`、`GfskParams` ほか）は、呼び出し側がリテラルで
組み立てる前提の部品であり、デコード API の一部ではない。

### 1.4 0.14 からの移行

**未リリース。** この節は、このリファレンスの他の部分と同じく `main` の説明である: ここのスニペットは crates.io の 0.14 以降に加わった API を使うことがある（§1 の `Encoded::tones()`、§1.3 の `ChannelSpec`）。`main` が加えたものは `CHANGELOG.md` の `## Unreleased` にある。

0.15 が変えるのは、呼び出し側が名指しできるものであって、デコーダの動作ではない。`Decoder<P>`、`DecodeParams`、`Extras`、`SlotInput`、
`Row`、`SlotResult` は元の場所にあり、**結果は変わらない**（tier A+B、ゴールデンも同じ）。ほとんどのアプリはそのまま再コンパイルできる。
影響を受けるのは、コードが (1) `engine::pipeline` をパスで名指ししている、(2) `internal-testing` を有効にしている、
(3) 下のオプション構造体をリテラルで組み立てている、(4) 下の enum をワイルドカード腕なしで `match` している、(5) `Encoded` のフィールドを読んでいる、のいずれかのときである。
変更点は `CHANGELOG.md` の `## Unreleased`（#693）にある。

**何がどこへ移ったか。**

| 0.14 | 0.15 |
|---|---|
| `engine::pipeline::{DecodeResult, DecodeStrictness, DecodeDepth, LlrEffort, FftCache, BudgetCheck, BudgetReport}` | `engine::frame::X`。変わるのはモジュール名だけ。再エクスポートは従来どおり: `ft8::decode`・`ft4::decode`・`fst4::decode`（`DecodeDepth`、`DecodeStrictness`、`DecodeResult`、`FftCache`。`LlrEffort` は `ft8::decode`）と `decoder`（`BudgetCheck`、`BudgetReport`） |
| `engine::pipeline::{decode_frame, process_candidate_basic, process_candidate_precomputed, refine_candidate_position, osd_escalation_gates, GenericPipelineProtocol, SnrCtx}`（`internal-testing` のときだけ公開） | デコードは `Decoder<P>`。関数そのものが要るテストやベンチは `mfsk_core::__internal::pipeline::X`（`internal-testing`。ドキュメントには出ず、semver の約束は無い） |
| `msg::decode_request`、`{wspr, jt9, jt65, q65}::DecodeRequest`、`q65::MultiPeriodRequest`、`q65::decode_request`、`fst4::rung_major`、`wspr::osd::capture`（`internal-testing` のときだけ公開） | `mfsk_core::__internal::` に同じパスを続ける。`msg::decode_request` は `__internal::msg::decode_request`、`DecodeRequest` は `__internal::{wspr, jt9, jt65, q65}::DecodeRequest` にもある |
| `wspr::decode::{debug_refined_sync, decode_scan_subtract}`、`fec::ldpc240_101::fst4_osd_diag_force_old`、`fec::ldpc::osd::npre1_pattern_counts`、`ft8::decode_block::compute_spectrogram_f32_timed`、`engine::sync2d::{ft4_sync_ref_prep_bench, ft4_aligned_cd0_bench}`（`internal-testing` のときだけ公開） | `__internal::wspr::decode::X`、`__internal::fec::ldpc240_101::fst4_osd_diag_force_old`、`__internal::fec::ldpc::npre1_pattern_counts`、`__internal::ft8::decode_block::compute_spectrogram_f32_timed`、`__internal::sync2d::X` |
| `Ft4CoarsePhasors::buffer_addrs()`（`internal-testing` のとき） | `__internal::sync2d::buffer_addrs(&phasors)`。公開型のメソッドが feature に依存しなくなった |
| `internal-testing` | `__internal` を足すだけで、ほかのパスは有無にかかわらず同じ。`mfsk-ffi` はもう有効にしない |
| `Encoded` のフィールド `tx.mode`、`tx.tones`、`tx.text`、`tx.hashed_calls` | `tx.mode()`、`tx.tones()`（`&[u8]`）、`tx.text()`（`&str`）、`tx.hashed_calls()`（`&[String]`）。トーンがモードと食い違わないようにフィールドは非公開にした。ほかから来たトーンは `engine::tx::synthesize::<P>` に渡す（#700） |
| `IqReceiver::set_prefix_points(id, points) -> bool` | deprecated（従来どおり動く）: `update_channel(id, ChannelSpec::from(&decoder))`。別のモードも断り、不明・音声チャンネルには `IqError` を返す。デコーダのものではないポイントは `ChannelSpec { prefix_points, .. }`（`&'static [usize]`）に入れる |

アプリのデコードの入口は `Decoder<P>` である。自分のコードから `DecodeRequest` や `decode_frame` を呼んでいたなら、`Decoder::<P>::new(DecodeParams)` と `decode(&SlotInput)` に移す。オプションは `P::Extras` にある（[§2](#2-デコード-api)）。
`ft8`・`ft4`・`fst4`・`wspr`・`jt9`・`jt65` のモジュールドキュメントのクイック例は、その形に直してある。

**`#[non_exhaustive]` を、もう一度。** 0.15 は、0.14 で開いたままだった型にも付ける。かかる負担は [§1.3](#13-013-からの移行) の3つと同じ:

| 型 | 直すこと |
|---|---|
| オプション構造体: `jtty::rx::Params`、`jt65::{ChaseParams, HintSpec}`、`uvpacket::rx::AfcOpts`、`uvpacket::rx::MultiChannelOpts`、`iq::RateTrackConfig` | `T { field, ..Default::default() }` や `T { field, ..base }` の代わりに `let mut p = T::default(); p.field = …;`。ベースの複製は `let mut p = base; p.field = …;` |
| 結果構造体: `jtty::rx::{FrameDecode, Subtracted}`、`msk144::decode::{SlotDecode, StreamDecode}`、`msk144::frame_decode::FrameDecodeResult`、`uvpacket::rx::{DecodedFrame, SlotEnergy, SyncStats}`、`jt65::rx::Jt65Demod`、`q65::{Caller, DxFromHistory}` | フィールドを読む。分解パターンには末尾の `..` を付ける |
| enum: `decoder::{Depth, ApMode, QsoProgress}`、`jt9::Jt9Depth`、`q65::rx::GridDepth`、`jtty::rx::SideChannels`、`jtty::pack::{ExchangeProfile, PackError}`、`uvpacket::{PackError, UnpackError, DecodeError}` | `match` に `_` 腕を足す |

意図して網羅的なままにしたもの: `msg::wspr::WsprMessage` と `msg::jt72::Jt72Message`（variant がそのままメッセージ形式なので、
`match` が網羅的であり続ける）と、フィールドそのものがフォーマットである型（`uvpacket::framing::FrameHeader`、`iq::ChannelId`、
`wspr::WsprPass2Candidate`）。

**コンパイラから見つける。** `unresolved import …engine::pipeline…` や `module … is private` は、上の最初の4行。
`cannot create non-exhaustive struct using struct expression`（E0639）はオプション構造体の行。`non-exhaustive patterns: `_` not covered`
（E0004）は enum の行。`field … of struct Encoded is private`（E0616）は `Encoded` の行。どれもコンパイルエラーになり、黙って変わるものは無い。

**C ABI、Kotlin、Swift。** 変更なし。ABI は 3 のままで、`include/mfsk.h` は再生成しても1バイトも変わらず、バインディングに新しいフィールドも無い。
見える影響は、この ABI が知らない `ApMode` に `MFSK_AP_OFF` を返すことだけで、新しいモードが足されるまで起こらない。

---

## 2. デコード API

mfsk-core は WSJT-X と同じやり方でデコードする。WSJT-X はモードごとに 1 つのデコーダ
（`jt9 -s`）を走らせ、GUI は周期ごとにパラメータブロック（`lib/jt9com.f90`）を埋めてから
デコーダに読ませ、デコーダが周期をまたいで保持するのは SAVE 変数とモジュール変数に
あるものだけである。`mfsk_core::decoder` がそのモデルである:

| WSJT-X | mfsk-core |
|---|---|
| 1 モード分のデコーダプロセス | `Decoder<P>` |
| `params` ブロック（`nfa`、`nfb`、`nfqso`、`ndepth`、`mycall`、`hiscall`、`lft8apon`…） | `DecodeParams`。周期の合間に `params_mut()` で変える |
| 1 周期分の音声（`id2`） | `SlotInput` |
| SAVE 変数が保持するもの（ハッシュ表、a7、平均スペクトル） | `P::State`。デコーダごとに、初回使用時に確保 |
| 無し: 本家にそのオプションは無い | `P::Extras`。モードごとに型付けされ、そのモードに無いオプションはコンパイルできない |

リクエストごとのオプションオブジェクトも、その横の一発 API も無い。録音ファイルは
`Decoder::<P>::new(params)` と `decode` 1 回である。その下の engine 関数
（`decode_frame`、`process_candidate_basic`、`GenericPipelineProtocol` トレイト、
ファミリ別の `DecodeRequest` 型）は `pub(crate)` で、下流がデコーダを迂回できない
ようにしてある。既定外の `internal-testing` feature は `mfsk_core::__internal` を足し、
クレート自身のテストと組込みビルド向けにそれらを再エクスポートする（ドキュメントには出さず、
semver の約束も無い）。`Decoder<P>` があるのは、スロットでデコードする 7 ファミリ（FT8・FT4・FST4・
WSPR・JT9・JT65・Q65）である。uvpacket・MSK144・JTTY は独自のエントリポイントを持つ
（[§2.5](#25-extras-と-decoder-の外にあるプロトコル)）。

**この API が従うルール。** どれも本家の振る舞いを意図して残したもので、これを知って
いれば以下の大半は予測できる。

1. **モードごとに 1 つのデコーダで、本家が保持するものを保持する。** ハッシュ表、FT8 の
   a7 の行、Q65 と JT65 の平均は `Decoder` の中にあり、デコーダ間で共有されず、
   `clear()` まで残る（[§2.1](#21-decoderp)）。
2. **パラメータブロックは WSJT-X のもので、各モードは本家のデコーダが読むものだけを
   読む。** モードが読まない項目は、`jt9` と同じく無視され、拒否はされない。
   [§2.2](#22-decodeparams-と-depth) の「読むモード」の列で確かめること。
3. **探索は `ndepth` と同様に `Depth` が決める。** ライブラリ独自のつまみ（`Tuning`）は、
   設定したときだけ設定を上書きする（[§2.5](#25-extras-と-decoder-の外にあるプロトコル)）。
4. **本家に無いものは、モードごとに型付けされた `Extras` の項目になる。** そのモードに
   無いオプションはコンパイルできない。`AnyDecoder` や C ABI 経由では `Unsupported`
   エラーになり、黙って無視されることはない。
5. **既定値は WSJT-X の GUI のもの**なので、何も設定しないデコーダは、何も設定しない
   WSJT-X と同じことをする。
6. **デコーダを迂回する道は無い。** その下の engine は `pub(crate)` なので、どの呼び出し側も
   同じ状態の扱いと同じ既定値を使う。

### 2.1 `Decoder<P>`

```text
pub struct Decoder<P: Decodable> { params, extras, state }
```

`Decodable` は、スロットでデコードする全 ZST が実装する。モード（`const MODE: Mode`）、
`type State`（本家が周期をまたいで保持するもの）、`type Extras`（本ライブラリが足すもの）、
`type Row`（そのモード固有の結果）を束ねる。

| メソッド | 効果 |
|---|---|
| `Decoder::new(params)` | そのブロックを持つデコーダ。最初のデコードまで何も確保しない |
| `Decoder::with_defaults()` | GUI でそのモードが持つブロック（[§2.2](#22-decodeparams-と-depth)） |
| `params()` / `params_mut()` | ブロック。GUI が書き換えるのと同様、周期の合間に変える。状態は保たれる |
| `extras()` / `extras_mut()` / `with_extras(e)` | そのモードのライブラリ独自オプション（[§2.5](#25-extras-と-decoder-の外にあるプロトコル)） |
| `decode(&SlotInput)` | 1 周期をデコード → `SlotResult<P::Row>` |
| `decode_with(&SlotInput, on_row)` | 同じ。見つかるたびに各行を `on_row` へ渡す（[§2.4](#24-ストリーミング配信)） |
| `decode_prefix(&SlotInput)`、`decode_prefix_with(&SlotInput, on_row)` | その周期でここまでの分を `period` 付きで: FT8 のチェックポイント A は約 11.8 s で行を返し、周期全体で完全な集合を返す（[§2.3](#23-早期デコードと計算予算)） |
| `unpack77(&[u8])` | パック済み 77 ビットメッセージをテキストにする。`<...>` は**このデコーダの**表で解決 |
| `learn_callsign(&str)` | このデコーダの表にコールサインを教える（`save_hash_call`）。ハッシュ呼出符号を持たないモードでは `false` |
| `clear()` | 周期をまたいで持っているものを全て忘れる（WSJT-X の "Clear Avg" と `ndepth & 128`） |

`Decoder<P>` は `Send` である（`Sync` は要求されない）: ワーカースレッドへ移して使い、
チャンネルごとに 1 つ持たせる。

**1 周期を入れて、行が出てくる。** `SlotInput` は、名目開始位置から始まる 1 周期分の
音声である:

| フィールド / コンストラクタ | 意味 |
|---|---|
| `SlotInput::i16(&[i16])`、`SlotInput::f32(&[f32])` | 音声。`Audio::I16`（`jt9` が `id2` として読むもの）または `Audio::F32`。フレーム系（FT8・FT4・FST4）は WSJT-X と同じく 16 ビット音声を取るので、`F32` はまず固定 RMS（`decoder::F32_TO_I16_RMS`）に揃えられる。WSPR・JT9・JT65・Q65 は `f32` で動くので、`I16` は 32768 で割られる。呼び出し側がレベルを選ぶことはない |
| `.period(n)` | 周期の UTC グリッド上の番号（`t / T`）。周期をまたぐ状態（FT8 の a7、各モードの平均）は、これが分かっているときだけ使われる。無ければ、単発の録音はその状態に触れない |
| `.budget(check)` | 締切の述語、[§2.3](#23-早期デコードと計算予算) |

`decode` にとって `SlotInput` は周期全体である。`decode_prefix` は代わりにその周期で
ここまでに届いた分を取り、FT8 の早期デコード（WSJT-X の nzhsym 41/47/50）に使う
（[§2.3](#23-早期デコードと計算予算)）。

`SlotResult<R>` は `rows: Vec<Row<R>>`（見つかった順）、`budget: BudgetReport`、
`candidates: Option<u32>` である。`candidates` は、この呼び出しで粗探索が残した候補の数で、呼び出しが**最初に
行った探索**のもの（FST4W を除く全モード。モードごとの定義は `docs/notes/CANDIDATES.md`）。FT8 の既定の `SicEarly` では、チェックポイント A を含む呼び出しでは A の探索、
プレフィックス列の最後の呼び出しでは A のデコードを引いた残りへのチェックポイント C の探索になる
（`qso3_busy`: 全体 480、A で 480、B は無し、最後 338）。探索をしなかった呼び出し（B のプレフィックス）と FST4W では `None`。探したものの数であって取りこぼしの数ではなく、
雑音の候補も数える（#696、#697）。
`Row<R>` は 1 つのデコードの 3 つの見え方を持つ:

| フィールド | 内容 |
|---|---|
| `decoded: Decoded` | モード共通の行: `text`（デコーダのハッシュ表で解決済み）、`freq_hz`、`dt_sec`、`snr_db`、`protocol`（ファミリー、`ProtocolId`: FST4・FST4W・Q65 のサブモードは 1 つのタグを共有する。正確な `Mode` はデコーダのもの（`AnyDecoder::mode()` または `P`）で、行をチャンネルやスポットへ送るアプリケーションは、skimmer がするようにモードを添えて送る。#700） |
| `detail: RowDetail` | それ以外でモード間に共通するもの: `sync_score`、`sync_cv`、`hard_errors`、`method`（どう復号したか: `Bp`、`Osd`、`Ap { iaptype }`、`ListA7`、`ListA8`、`SoftCombined { periods }`。JT65・Q65 は `None`、WSPR・JT9・FST4W は `SoftCombined` のみを報告）、`pass`（そのモード固有の id で、意味はモードごとに違う: `method` を読む。id の一覧は `docs/notes/PASS_IDS.md`）、`info`（メッセージのビット、全モード）、`hash_resolved`（`<...>` の解決に表が要った）、`delivery`（`decode_with` の何番目の配信か、だったか: [§2.4](#24-ストリーミング配信)）、`stage`（`decode_prefix` の呼び出し列からなら `Early` / `Final`、それ以外は `None`）、`copied_last_tx`（Q65 Pileup）。3 つの数値は `Option` で、モードが測らないものは `None`: WSPR・JT9・JT65・Q65、および sync の 2 つについては FT8 の a7 / a8 リストデコード。`sync_score` はモード自身の探索の尺度で、モード間では比べられない |
| `native: R` | そのモード固有の結果: `DecodeResult`（FT8・FT4・FST4）、`WsprResult`、`Jt9Result`、`Jt65Result`、`Q65Result` |

**周期をまたぐ状態**はデコーダごとに独立している。同一モードの 2 チャンネルも
それぞれ独自の表と平均化の履歴を持つ。

| モード | `State` | 本家 |
|---|---|---|
| FT8・FT4・FST4 | `FrameState`: コールサインのハッシュ表。`a7` extra を有効にした FT8 は直近 2 周期分の復号結果も | `packjt77`、`ft8_a7.f90` |
| Q65 | `Q65State`: ハッシュ表、シンボルスペクトルの移動平均（`s1a`、`navg`）と直近の周期番号 | `packjt77`、`q65.f90` の SAVE |
| WSPR | `WsprState`: OSD が、Fano が既に聞いた局を確認できるようにするコールサイン表（上限なし） | wsprd の `hashtable.txt` |
| JT9 | `()` — 72 ビットメッセージはハッシュ呼出符号を運ばない | — |
| JT65 | `Averager`: `avg65` が合算する周期（最大 64、各 63 × 64 のシンボル電力。1 つ 16 KB で、来た分だけ確保） | `jt65_decode.f90` の `avg65` |

**メッセージの平均化**は既定で無効。チャンネルごとに 1 つのデコーダを使い続け、
受信しなかった周期も含めて UTC 上の実際の周期番号を渡す。JT65 と Q65 は各モード
固有のスペクトル平均を使う。FT8・FT4・FST4・FST4W・JT9・WSPR では同じ設定で
ライブラリ独自の周期間の軟判定合成を有効にできる。

```rust
use mfsk_core::{Ft8, Mode};
use mfsk_core::decoder::{Decoder, DecodeMethod, default_params};

let mut rx = Decoder::<Ft8>::new(default_params(Mode::Ft8).averaging(true));
let mut receive = |pcm: &[i16], utc_seconds: i64| {
    for row in rx.decode_i16(pcm, Some(utc_seconds.div_euclid(15))).rows {
        if let Some(DecodeMethod::SoftCombined { periods }) = row.detail.method {
            println!("{} ({periods})", row.decoded.text);
        }
    }
};
```

同期した候補の通常復号に失敗すると、**同一の符号化メッセージ**の受信結果を
今回を含めて最大 8 回分合成する。FT8・FT4・FST4・JT9 は直近 14 周期のうち
偶奇が同じ周期を使う。FST4W と WSPR は偶奇を問わず最大 32 周期さかのぼる。
SIC や `decode_prefix` の繰り返しでも同じ周期を重複して数えない。
番号のない録音は履歴を参照も更新もしない。

未復号の候補を各周期最大 32 件保持する。周波数、時間ずれ、軟判定値の相関で
候補を選び、復号した符号語を各周期の観測値と照合する。レポートやグリッドが
変わると別のメッセージになる。この確認で混信による誤りを減らせるが、特に CRC の
ない JT9 と WSPR では同一局の送信であることを保証できない。SNR と時刻は今回の
受信値。復号に成功した信号の履歴は削除する。周期番号を戻したとき、探索帯域を
変えたとき、平均化を切って番号付きの周期を復号したときに軟判定の履歴が消える。
受信する RF チャンネルを変えたら `clear()` を呼ぶ。

ハッシュは候補ループの**後**に、単一スレッドで、デコード順に解決・学習される
（`unpack77_learn`）: メッセージは、自分が導入する呼出符号で自身のハッシュを解決
しないし、周期 *n* で聞いた呼出符号は**同じ**デコーダの周期 *n*+1 の `<...>` を解決する。
表は最初の挿入時に 1 ブロックとして遅延確保されるので、`Decoder::new` は組込みヒープ
では何も消費しない。

```rust
use mfsk_core::decoder::{DecodeParams, Decoder};
use mfsk_core::ft8::Ft8;
use mfsk_core::msg::wsjt77::pack77_type4;

// "<JA1ABC> JL1NIE/1 RR73": 標準コールサインは 12 ビットのハッシュで運ばれる。
let msg77 = pack77_type4("JL1NIE/1", "JA1ABC", "RR73", false).unwrap();

// 新しいデコーダには、そのハッシュが誰のものか分からない ...
let mut decoder = Decoder::<Ft8>::new(DecodeParams::for_band((200.0, 3_000.0)));
let blind = decoder.unpack77(&msg77).unwrap();
assert!(blind.contains("<...>"), "{blind}");

// ... その呼出符号を聞いたデコーダには分かるが、別のデコーダには分からないまま。
assert!(decoder.learn_callsign("JA1ABC"));
assert!(decoder.unpack77(&msg77).unwrap().contains("<JA1ABC>"));
let other = Decoder::<Ft8>::new(DecodeParams::for_band((200.0, 3_000.0)));
assert!(other.unpack77(&msg77).unwrap().contains("<...>"));
```

**実行時にモードを選ぶ: `AnyDecoder`。** `AnyDecoder::new(Mode, DecodeParams)` は、
このビルドが持つ `registry::Mode`（`Mode::ALL`、名前からの検索は `Mode::from_name`）ごとに
1 つのバリアントを持つ enum で、`match` で振り分けられる: `Box<dyn>` も、デコード経路での
確保も無い。モードをデータとして持つコード向けにある: IQ レシーバの呼び出し側
（[§2.7](#27-広帯域-iq-入力)）、C ABI、GUI。メソッドは `Decoder` のものと対応し、結果は
結果も `Decoder` と同じ形である:
`AnySlotResult` は `SlotResult<()>`、つまり `Row<()>`（`decoded` と `detail`。モード固有の結果は消してある）の
行と `budget` を持つ。`decode_with` も同じ `OnRow` コールバックを `Row<()>` で取る（モード固有の結果が欲しい
コードは型付きの `Decoder<P>` を持つ）。`extras_mut()` は `match` するための `AnyExtras` を返し、
`extras()` はその読み取り専用版 `AnyExtrasRef` を返す。`set_ap_hint` は自由形式の AP ヒントを、それを取る
モードに設定して、取らないモードでは `Err(Unsupported { mode, option })` を返す（`Decoder<P>` にもあり、
`ap_hint` を持つ 4 モードで使える）。`wcalls()` / `set_wcalls()` は FST4W の既知コールのリストで、
`set_wcalls` は他のモードには `WcallsError::Unsupported`、長すぎるリストには `WcallsError::TooManyCalls` を返す。
`decode_i16(audio, period)` は短縮形である（`Decoder<P>` にもある）。`AnyDecoder` は、プロトコル feature が少なくとも
1 つあるときだけ存在する。

```rust
# #[cfg(all(feature = "ft8", feature = "wspr"))] {
use mfsk_core::Mode;
use mfsk_core::decoder::{AnyDecoder, AnyExtras, DecodeParams};
use mfsk_core::msg::ApHint;

let mut dec = AnyDecoder::new(Mode::Ft8, DecodeParams::for_band((200.0, 3_000.0)));
dec.set_ap_hint(Some(ApHint::new().with_call1("CQ").with_call2("JA1ABC"))).unwrap();
if let AnyExtras::Ft8(e) = dec.extras_mut() {
    e.a7 = true; // そのモード固有のオプション。型付き
}
assert_eq!(dec.mode(), Mode::Ft8);

// WSPR に AP ヒントは無い: 不一致は no-op ではなくエラー値になる。
let mut wspr = AnyDecoder::with_defaults(Mode::Wspr);
assert!(wspr.set_ap_hint(None).is_err());
# }
```

### 2.2 `DecodeParams` と `Depth`

`DecodeParams` は `lib/jt9com.f90` の `params` ブロックである（`#[non_exhaustive]`。
モードの既定値 `default_params(mode)` か素の `DecodeParams::for_band((lo, hi))` から、
チェーンするセッターで作る。帯域だけ変えるなら既定値から始める: `default_params(mode).band(lo, hi)`、#711）。**各モードは、自分の
本家デコーダが読むものを読み、残りは無視する（`jt9` と同じ）**: フィールドがあるからと
いって、そのモードにオプションが存在することにはならない。GUI が送れない値は、モードに渡る前に無害にされる
（#717）: 帯域の端は 0〜6000 Hz に収められ、有限でない Rx / Tx 周波数と、有限でないか負の許容幅は未設定として扱う。
`params()` は設定した値をそのまま返す。

| フィールド | 本家 | 読むモード |
|---|---|---|
| `band_hz` | `nfa`、`nfb` | WSPR 以外の全モード（wsprd は帯域を受け取らない） |
| `rx_freq_hz` | `nfqso` | FT8（10 Hz 以内の候補を先にデコード、相手を名指す仮説はこの周波数の 50 Hz 以内だけ、a8、sniper の中心）、FT4 と FST4（同じ AP 規則）、FST4W（探索の中心）、JT9（Rx 周波数パス）、Q65（q3 リスト復号と、近くの最良の同期点での `q65_dec0` の `q012` + `q65_loops` の段） |
| `tol_hz` | `ntol` | FST4W（探索の幅）、JT9（既定 50 Hz）、JT65（平均化の窓）、Q65（F Tol、既定 10 Hz） |
| `tx_freq_hz` | `nftx` | FT8: この周波数の 50 Hz 以内で両コールサインの仮説 |
| `depth` | `ndepth & 7` | 全モード。下の表 |
| `averaging` | JT65 と Q65 では `ndepth & 16` | `SlotInput::period` を指定した全スロットモード。二元符号の 6 モードは軟判定値を合成する。 |
| `deep_search` | `ndepth & 32` | JT65: 既知局との相関 `hint65`（`Jt65Extras::known_calls`。MYCALL と DX 局は `station` と `qso`） |
| `station` | `mycall`、`mygrid` | `call`: FT8・FT4・FST4（AP）、JT65（deep search）、Q65（AP リストとパス）。`grid`: 読むモードは無い |
| `qso` | `hiscall`、`hisgrid`、`nQSOProgress` | コールサインは `station.call` と同じ。`progress` は FT8・FT4・FST4・Q65 |
| `ap` | `lft8apon`、`lapcqonly` | FT8・FT4・FST4・Q65: `ApMode::{Off, CqOnly, Full}`（JT65 の AP は未移植、#703） |
| `contest` | `ncontest` | FT8（`/R` と `TU; ` のメッセージを残す、[§2.6](#26-メッセージの受理)。コンテストの `CQ` トークン。Fox）、FT4 と FST4（`CQ` トークン）、Q65（`CQ` トークン、コーラーのリスト） |
| `eme_delay` | `emedelay` | FT8（報告する `dt` が 2 秒遅くなる）、Q65（探索窓の遅い側の端が +5.5 s、Q65-15 では +4.0 s に動く）。FST4 / FST4W（時間の探索が DT -1〜+2 s から 2.5 s ± 1.5 s に移る） |

モードごとの完全な表と条件は、下の `params_read` にある。

**既定値は GUI に従う。** `Decoder::with_defaults()` と `decoder::default_params(mode)` は
`Depth::Deep`（GUI の `NDepth` 既定）、**FT8 と JT65 は AP オフ**（"Enable AP" の
チェックボックスが未チェックで始まる。他のモードにはボックスが無い）、GUI が暗に持つ帯域
を返す: GUI 自身は帯域を持たない（`nfa` はウォーターフォールの左端、`nfb` は右端）ので、
FT8 と FT4 は `jt9` のコマンドラインの 200〜4000 Hz、FST4 は GUI 自身の F Low / F High
である 600〜1400 Hz、FST4W は `jt9 -W` の 1400〜1600 Hz、WSPR・JT9・JT65・Q65 は各自の
`search::default_search_params()` の帯域になる（[§8.1](#81-protocols-レジストリ) の表）。`DecodeParams::for_band` は素の
ブロックである: `Deep`、AP は `Full`、自局も QSO も無し。自局のコールサインが無いと残るのは
盲目の `CQ` 仮説だけなので、`ApMode::Off` である `default_params(Mode::Ft8)` とは同じ
ではない。

**モードが読むフィールド: `decoder::params_read(mode)`**（#698）。モードのデコーダが、
何らかの設定のもとで*読み得る*フィールドの集合 `ParamFields`（`ParamField` の集合）を
返す。集合の外のフィールドはそのモードでは何も変えないので、アプリはどの設定が効くかを
示せる（隠してよいのは集合の外だけ）。FST4・FST4W・Q65 は全サブモードを指す。

| フィールド | FT8 | FT4 | FST4 | FST4W | WSPR | JT9 | JT65 | Q65 |
|---|---|---|---|---|---|---|---|---|
| `band_hz` | ✓ | ✓ | ✓ | ✓¹ | ⁷ | ✓ | ✓ | ✓ |
| `rx_freq_hz` | ✓ | ✓ | ✓ | ✓ | | ✓² | ¹¹ | ✓⁸ |
| `tol_hz` | | | ¹⁰ | ✓ | | ✓² | ✓³ | ✓⁸ |
| `tx_freq_hz` | ✓ | | | | | | | |
| `depth` | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| `averaging` | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| `deep_search` | | | | | | | ✓ | |
| `station.call` | ✓⁴ | ✓⁴ | ✓⁴ | | | | ✓⁵ | ✓⁸ |
| `station.grid` | | | | | | | | |
| `qso.his_call`, `qso.his_grid` | ✓⁴ | ✓⁴ | ✓⁴ | | | | ✓⁵ | ✓⁸ |
| `qso.progress` | ✓⁴ | ✓⁴ | ✓⁴ | | | | | ✓¹² |
| `ap` | ✓⁴ | ✓⁴ | ✓⁴ | | | | ⁶ | ✓⁸ ¹² |
| `contest` | ✓⁹ | ✓⁴ | | | | | | ✓⁸ |
| `eme_delay` | ✓ | | ✓ | ✓ | | | | ✓ |

1. FST4W: `rx_freq_hz` / `tol_hz` が未設定のときの代わりとしてだけ（`fst4w.rs`）。
2. JT9: 広帯域スキャンに加えて `rx_freq_hz` 付近（±`tol_hz`）を再度試すパス（`jt9_decode.f90` の `nqd = 1`）。`tol_hz` は `rx_freq_hz` があるときだけ。
3. JT65: `averaging` のときだけ。
4. FT 系の QSO 文脈 AP（`frame.rs`、`qso_hint`）: モードの `Extras::ap_hint` を与えると読まれない（そちらで置き換わる）。FT4 と FST4 は `Depth::Fast` では AP を走らせず、FT4 は Fox / Hound の contest 設定でも走らせない。
5. JT65: `deep_search` のときだけ（ヒントバンク）。
6. JT65 は AP の設定を読まない: WSJT-X の AP パス（`extract.f90`）は未移植（`jt65/chase.rs`、#703）。
7. WSPR は wsprd のベースバンド全体（1500 ± 187.5 Hz）を探す。`wsprd` も帯域を受け取らない: `fmin` / `fmax` は ±110 Hz の固定値で（`wsprd.c:781`）、この移植はその絞り込みを `WsprExtras::freq_span_hz` を設定したときだけ行う（`wspr/decode.rs`、#697）。`default_params` は WSPR にも帯域を設定するが、WSPR はそれを無視する。
8. Q65: `rx_freq_hz` / `tol_hz` は `nfqso` / `ntol` で、AP リストと平均化 q3 デコード（`q65_decode.f90:520-533`）と、`ntol` 以内の最良の同期点での `q65_dec0` の段（`q65_dec_q012` と `q65_loops`。C/D/E で、これのないスキャンに対し約 1〜1.8 dB）の位置を決める。そのあとの候補リストが `band_hz` を探す（`score_threshold` は読まない: 採否は `q65_ccf_22` の SNR 6。`max_candidates` は 20 が上限）。`station.call`・QSO のコールサイン・`ap`・`contest` が AP リストを組み立てるのは、`ap` が Off でなく、自局のコールサインがあり、`rx_freq_hz` が設定されているとき（リストを変える contest は `Contest::GridExchange` だけで、平均化の `averaged_ap_list` は Rx 周波数なしでもそのリストを使う）。
9. FT8 は `ap_hint` の有無にかかわらず、メッセージフィルタ（`/R`、`TU; `、§2.6）のためにも `contest` を読む。
10. **WSJT-X と異なる**（#704）: 本家は FST4 のノイズブランカのスイープ幅を `ntol` で決める（`fst4_decode.f90:318-319`）。ここでは `Fst4Extras::noise_blanker` の `Sweep { ftol_hz }` が決める。
11. JT65: 本家が `nfqso` を読むのは VHF / 単一デコードの経路だけ（`jt65_decode.f90`）で、それらは未移植。
12. Q65 の AP パス（下記）: `Q65Extras::ap_hint` を与えると読まれない（そちらで置き換わる）。`fading` 指標でも読まれない。

本家の
デコーダが `mygrid` を読まないのと同じく、`station.grid` を読むデコーダは無い。
`tests/params_read.rs` が空欄を合成信号で確かめる（そのフィールドを変えてもデコードは
変わらない）。ただし既定の設定の強い信号では届かない欄（AP 文脈の後ろにある欄。テストに列挙）は除く。C・Kotlin・Swift: `mfsk_mode_fields_read`、`BINDINGS.md` §2.3。

**`Depth` は、`ndepth` と同様に、探索設定の全てを決める。** ただしモードの `Tuning`
extra で設定したものは除く（[§2.5](#25-extras-と-decoder-の外にあるプロトコル)）。 `Fast`・`Normal`・`Deep` は
`ndepth` の 1・2・3 で、モードごとに、そのモードの本家デコーダがそれらに対して設定する
ものを、行単位で設定する（引用は各 `Decodable` 実装にある。出典は v3.2.0-rc1 の export で、
2.7 のツリーではない）:

| モード | Fast | Normal | Deep | 本家 |
|---|---|---|---|---|
| FT8 | sync 2.1、候補 1000、OSD なし、フラット SIC 2 ラウンド、nsync 下限 8 | sync 2.1、OSD、`SicEarly`、下限 8 | sync 1.3、OSD、`SicEarly`、下限 6 / 7 | `ft8_decode.f90:175-181`、`ft8b.f90:178-180,430-437` |
| FT4 | sync 1.18、候補 200、1 パス、OSD なし、AP なし | 3 パス、OSD なし | 3 パス、OSD あり | `ft4_decode.f90:31,192-203,323-324` |
| FST4 | minsync 1.20（FST4-15 は 1.15）、候補 200、OSD あり、`i0 ± 1` タイミング再試行なし、AP なし | + 再試行（`jittermax`） | 同じ | `fst4_decode.f90:53,234-248,308-309,421-423` |
| WSPR | `wsprd -qB`: 2 パス、ジッタなし | `-C 500 -o 4`: 3 パス、OSD あり | `+ -d`: 候補が増える | `wsprd.c:819-900`、GUI の `mainwindow.cpp:2824-2826` |
| JT9 | Fano limit 5000、`ccflim` 3.0 | 10000、2.7 | 30000、2.5（Rx 窓のパスは常にこれ） | `jt9_decode.f90:205-223` |
| JT65 | 2 パス、`nvec` 100 | 2 パス、1000 | 4 パス、1000 | `jt65_decode.f90:110-119` |
| Q65 | `maxiters` 40、`(idf, idt, maxdist)` (1, 1, 4) | 60、(3, 3, 5) | 100、(5, 5, 5) | `q65_decode.f90:183-188`、`q65_loops.f90:27-40` |

**QSO 文脈の AP（FT8・FT4・FST4）。** AP の仮説は、本家の `naptypes` 表
（`ft8b.f90:55-70`、`ft4_decode.f90:132-137`、`fst4_decode.f90:133-138`）を通して
`station`・`qso`・`ap` から導かれる。`station` が設定されていなければ何も走らない。
`nQSOProgress` ごとに 1 周期で試される `iaptype`（1 = `CQ ??? ???`、
2 = `MyCall ??? ???`、3 = `MyCall DxCall ???`、4 / 5 / 6 = タイプ 3 の末尾が
`RRR` / `73` / `RR73`）:

| `qso.progress` | FT8 | FT4、FST4 |
|---|---|---|
| `Calling` | 1, 2 | 1, 2 |
| `Replying`、`Report` | 2, 3 | 2, 3 |
| `RogerReport`、`Rogers` | 3, 4, 5, 6 | 3, 6 |
| `Signoff` | 3, 1, 2 | 3, 1, 2 |

種別 2 以降は、本家が 2 つのコールを詰めるメッセージが種別 1 になる必要がある: 複合コールの `qso.his_call` は
それらを止め、`/R` は止めない。**FT8 では `/P` の `station.call` や `qso.his_call` でも走る**（型 2 の
メッセージ。`ft8apset.f90` との違い）。`qso.his_grid` があれば a8 リストデコーダも走る。FT4・FST4・Q65 では
`/P` は種別 2 以降を止める。`PJ4/K1ABC` のような非標準の `station.call` は、FT8 と Q65 ではハッシュとして固定し
（`ft8apset`）、FT4 と FST4 では種別 2 以降を止める。
タイプ 3 以上は、Rx または Tx 周波数の 50 Hz 以内でだけ走る。`ApMode::CqOnly` はタイプ 1 を
残し、`Off` は何も残さない。FT4 と FST4 は `Fast` では AP を走らせず、Fox（と FT4 の Hound）
も走らせない。盲目の `CQ` はコンテストのトークン（`CQ TEST`、`CQ FD`、`CQ RU`）を使う。
Hound の「950 Hz 未満のみ」は適用していない。自由形式の `ap_hint` extra
（[§2.5](#25-extras-と-decoder-の外にあるプロトコル)）は、設定されるとこの導出を**置き換える**。
FT8 の a8 は、ヒントが MyCall、DxCall、相手のグリッドを持ち、Rx 周波数があるときに走る。
a7 は `a7` extra である。

**QSO 文脈の AP（Q65）。** 同じフィールドから `q65_ap.f90` のパスを作り、AP なしのパスのあとに順に試す。AP リストデコードには
`standard_qso_codewords`（またはコンテストのリスト）を使う。`q65_loops` は `qso.progress` に従う: `Calling` は 1, 2、
`Replying`・`Report` は 2, 3、`RogerReport`・`Rogers` は 3 のあと 4〜6 をまとめた 1 パス（空欄 / `RRR` / `RR73` / `73` の
ビットは固定しない）、`Signoff` は 3, 1, 2。CQ のパスは自局の設定がなくても走る。`CqOnly` は種別 1 だけ、Fox・Hound は走らない。
Rx 周波数の段（`q65_dec_q012`）は本家と同じく自分で文脈を決める: `ap` が `Off` 以外なら、`progress`・コンテストによらず 1, 2
（`CqOnly` では平均スペクトル側だけ種別 1 のみ）。コールの詰め方は FT8 と同じ（上）。
AP リストは Rx 周波数でだけデコードする。
Rx 周波数がないとき、自分で渡した `Q65Extras::ap_list` があればそれだけをデコードする。fading 指標（`Q65Extras::fading`）はこれらのパスを走らせない。
未移植: EU VHF・Field Day・RTTY Roundup の種別 2 以降の
ビット配置（これらのコンテストでは `q65_loops` は CQ パスだけ）。`Q65Extras::ap_hint` を与えるとパスは置き換わる。

**戦略拡張はファントムデコードの出どころである。** この suite が出荷した偽デコードの
バグ2件はどちらも減算経路にあった（#243 は `__staged_sic`、#253 は `.sic_early()`）。
そのため新しい戦略は、同じ PR で精度ガードと一緒に出荷する。

### 2.3 早期デコードと計算予算

ライブで使うとき、録音にはない 2 つのことがデコーダに求められる。相手局に**この周期のうちに**
応答できるほど早く行を出すこと、そして呼び出し側の持ち時間が尽きたらデコードを終えること。
WSJT-X は前者を、FT8 を周期の伸びていく先頭部分に対して 3 回デコードすることで、後者を自前の
壁時計で打ち切ることで実現している。mfsk-core は前者を本家のアルゴリズムのまま保ち、後者は
仕組みを変えた。どちらもこの API の 2 つの規則から出てくる:

- **周期の段階の間で要るものは `Decoder` に置く。** `ft8_decode.f90` が SAVE 変数を
  置く場所であり、0.13 が周期をまたいで持つものをすでに全部置いている場所である。
  呼び出し側は音声を渡すだけで、デコーダの進み具合を持ち歩かない。
- **ライブラリは時計を読まない。** 時刻はサンプル数で、締切は呼び出し側の述語である。
  同じコードがデスクトップ、wasm、MCU で動き、その 3 つは時計が違う。また、プロセスは
  スロットの途中で止められうる。

#### 早期デコード: 本家の 3 つのチェックポイント

`ft8_decode.f90`（v3.2.0-rc1）は 3 つのサンプル数で走る。単位は 3456 サンプルで、これは
`jt9` のストリーミングブロック（JT9 の半シンボル）であって FT8 のシンボルではない。数が
半端に見えるのはそのためである:

| | `nzhsym` | サンプル | 時刻 | すること |
|---|---|---|---|---|
| A | 41 | 141 696 | 11.8 s | 末尾をゼロにし、同期 + デコードを 3 パス、**AP なし**。行を保持する |
| B | 47 | 162 432 | 13.5 s | **探索しない**: フレームが先頭部分に収まる A の行を引き算する |
| C | 50 | 172 800 | 14.4 s | B で掃除した先頭 + 新しい生の末尾。B から回した A の行を引き算し、AP 付きで 3 パス、a7 と a8 |

`Ft8Strategy::SicEarly` はこのアルゴリズムである。
`Depth::Normal` と `Deep` が選ぶ戦略で、`Fast` は代わりにフラットな SIC を 2 ラウンド走らせる
（`ndepth == 1` は 50 より前に何も走らせない）。意図して保っている点:

- **各チェックポイントは、そのサンプル数より後ろの中身をゼロにした全長のバッファを見る。**
  短いバッファではない: 端の近くで見つかったフレームも、引き算する参照波形の分の余地が要る。
  WSJT-X の `dd` / `id2a` が固定長 `15*12000` の配列なのも同じ理由である。
- **B は収まるものだけを引き算する。** 12.64 s のフレームが B のサンプル数を越えて終わる行は
  ゼロの末尾に合わせ込まれてしまうので、生の末尾がある C に回す。どちらも引き算の前に、本家の
  `lrefinedt` と同じく行の `dt` を ±90 サンプル探し直す: A の `dt` は粗い早期パスから来たもの
  だからである。
- **C は B のサンプル数で継ぎ合わせる**: 先頭は B の残差、そこから後ろは生の音声。A 自身の
  残差は捨てる（本家は B で `dd = iwave` を読み直す）。
- **フラットな 1 パスへの退避が 2 つ**: 音声が A のサンプル数より短いとき、そして A が何も
  見つけなかったとき（本家は B の探索と C の継ぎ合わせを `ndec_early >= 1` で条件付けている）。
  バッファ全体へのフラットなパスは、同じだけかそれ以上を見つけ、少なくはならない。

**走らせ方は 2 通り。** `decode` / `decode_with` は周期全体を取り、A・B・C を 1 回の
呼び出しで走らせる。`decode_with` では A の行が先にコールバックへ届くが、それは周期が
終わってからである。**`decode_prefix` / `decode_prefix_with` は、各チェックポイントを
その音声が届いた時点で走らせる**（[#572](https://github.com/jl1nie/mfsk-core/issues/572)）。
これで A の行は約 11.8 s でライブの呼び出し側に届き、次の周期で応答するのに間に合う:

```rust
use mfsk_core::decoder::{Decoder, SlotInput, Stage};
use mfsk_core::ft8::Ft8;

let mut rx = Decoder::<Ft8>::with_defaults();
let period = vec![0i16; 180_000]; // 1 周期がブロックで届く
let mut buf: Vec<i16> = Vec::new();
for block in period.chunks(4_800) {
    buf.extend_from_slice(block);
    let out = rx.decode_prefix_with(&SlotInput::i16(&buf).period(42), &|row| {
        if row.detail.stage == Some(Stage::Early) {
            // 次の周期でこの局に応答するのに間に合う
        }
    });
    if buf.len() == 180_000 {
        println!("この周期で {} 行", out.rows.len()); // 完全な集合
    }
}
```

設計が決めていること、とその理由:

- **段階はデコーダが推定し、呼び出し側はその周期でここまでに届いた全部を周期番号と一緒に
  渡す。** 段階を呼び出し側に名指しさせる形はどれも、デコーダの進み具合の写しを呼び出し側に
  持たせていた。FT8 は 141 696 サンプル（A: 行が返り、`Stage::Early` が付く）、162 432
  （B: 収まる A の行を引き算し、何も返さない）、周期全体の 180 000 サンプル（残り全部と、
  本家が `nzhsym == 50` でだけ走らせる a7・a8）で動く。その間の呼び出しはすぐ戻る。
  先頭部分を短くしても安くはならない（スペクトログラムとスロット FFT は固定長）ので、
  呼び出し側が選べるのは*いつ*呼べるかである。
- **どの呼び出し順にも意味があり、`decode` と同じところで終わる。** 呼び出しは飛ばしても
  繰り返してもよい。最後の呼び出しの行はその周期の完全な集合で、同じ 16 ビット音声に対する
  周期全体の `decode` と同じ行が同じ順で返る（`tests/decoder_prefix.rs`、`fixed-point` でも）。
  飛ばされた B は、`decode` と同じやり方で最後の呼び出しが行う。最後の呼び出しの後に同じ
  周期で呼べば、デコードせずに同じ集合を返す。別の周期の呼び出しは前の状態を捨てる。
- **行の配信はその周期を通じて 1 回。** `RowDetail::delivery` はその周期の呼び出し全体で
  数えるので、最後の集合は前の呼び出しが流した行と対になり、その A の行は `Stage::Early`
  のままである。行は周期の開始時点のコールサイン表で解決され、最後の呼び出しは `decode` と
  同じく集合全体をデコード順に解決する。
- **周期の最初の呼び出しが見たものは、その周期の間固定する**: 戦略と探索、`f32` 音声の
  ゲイン（先頭部分ごとに RMS が変わるため）。そのため `f32` 入力は `i16` と同じメッセージを
  見つけるが、周期全体でゲインを決める `decode` とはバイト単位では一致しない。
- **周期番号が無ければ状態も無い。** `SlotInput::period` の無い prefix 呼び出しは、渡された
  音声の一回限りの `decode` である。最後の呼び出しに達しなかった周期は a7 の状態を残さない。
- **早期デコードの無いモードに能力チェックは要らない。** 音声が周期全体になるまで何も返さず、
  そこでデコードする。FT8 の `Depth::Fast`、single pass、sniper もこれに当たり、本家の
  `ndepth == 1` が 50 より前に何も走らせないのと同じである。

`decode_prefix` は `decode` と同じく同期で CPU を使い、段階の処理の間は呼び出しスレッドを
占有する。取り込みをそのスレッドと共有せず、`SlotInput::budget` で上限を付ける。C ABI にも
同じ組（`mfsk_decoder_decode_prefix_i16` / `_f32`、[`BINDINGS.md`](BINDINGS.ja.md) §2.2）が
あり、Kotlin と Swift のデコーダには `decodePrefix` がある。`IqReceiver` は、チャンネルが
求めれば先頭部分も渡す（§2.7「IQ での早期デコード」）。C ABI の push 型ハンドルも早期デコードする:
`mfsk_iq_push` は既定で、`mfsk_stream_*` はデコーダのポイントを渡したとき（`BINDINGS.md` §2.5、§2.8.2）。ボードは方針として低レベルの項目の上で独自の先頭部分パスを保つ。設計と
測定: [`EARLY_DECODE_DESIGN.md`](../notes/EARLY_DECODE_DESIGN.md)。

**FT4 に `SicEarly` が無いのは欠落ではない。** 周期が半分なので応答を決める時間も短そうに
見えるが、効くのは信号の終わりから送信開始までの余裕で、FT4 の方が**大きい**: 1.96 s 対
FT8 の 1.86 s（7.5 s の周期に 105 × 576 サンプル、対 15 s に 79 × 1920）、しかも探索する
バッファは半分である。本家はそこでチェックポイントを必要としなかったし、足せば移植ではなく
WSJT-X からの乖離になる。

#### 計算予算

`SlotInput::budget(check)` は呼び出し側の述語（`&(dyn Fn() -> bool + Sync)`）を取る。
**単位は候補である**: 全モードが候補を試す前に候補ごとに 1 回述語に問い合わせ、`false` なら
そこで探索を止める。次の 3 つは意図して打ち切らない:

- **実行中の候補は最後まで走る。** 予算はその FEC 処理にすでに払っており、途中で捨てれば
  コストを払って答えを捨てることになる。
- **粗い探索は打ち切らない。** 候補を順位付けるのはこの探索で、その順位があるから打ち切りは
  最も弱い候補から削れる。
- **Q65 の平均化デコードは打ち切らない。** その仕事の単位は候補ではなく 1 周期分のスペクトル
  である。

**`SicEarly` では予算はチェックポイントに沿う。** A と C の探索での候補ごとの問い合わせに
加えて、A の後に 1 回、B と C では各行の引き算の前に問い合わせる。
`subtract_signal_lpf_refine_dt` 1 回は 60〜150 ms かかり（ネイティブと wasm32 で測定、#587）、
問い合わせの無いループでは 300 ms の予算が 0.95 s まで走り続けた。A の間に予算が尽きると B と
C はまるごと飛ばす: C の探索は最初の問い合わせで断られるので、B の引き算は誰も探索しない残差を
掃除するだけになるからである。したがって打ち切りが残すのは、すでに配信された A の行である —
早期デコードが、そのまま穏やかな縮退にもなっている。

**打ち切りがやり残したこと**は `SlotResult::budget`、`BudgetReport` が伝える。これで呼び出し側
は「何も無かった」と「有望な候補をキューに残したまま時間切れになった」を区別できる:

| フィールド | 意味 | 埋めるモード |
|---|---|---|
| `exhausted` | 述語が少なくとも 1 回止めた | 全モード |
| `candidates_skipped`、`stages_run` | 見送った単位と実行した単位: 候補 1 つ、または FT4 の `SicRounds(n)` では SIC ラウンド 1 つ（ラウンドを 1 回のまとまりとして引き算するため） | FT8、FT4、FST4 |
| `cut_at_sync` | スキップした最良候補の Costas 同期品質。FT8 のスケジューラが並べるキー | FT8 |
| `cut_at_score` | その同期スコア、モード自身の探索の尺度で | FT8、FT4、FST4 |
| `rows_subtracted` | B と C で引き算した行数。`exhausted` が立っていて行数より小さければ、打ち切りは探索中ではなく後片付けの最中に起きた | FT8 `SicEarly` |

WSPR・JT9・JT65・Q65 で意味があるのは `exhausted` だけである: 件数は `0` のままなので、
`candidates_skipped == 0` は「何もスキップしなかった」を意味しない。問い合わせる場所は、WSPR は
全パスで生き残り候補ごと、および候補のラダーの段の間（走査が rayon 上なので停止は
`AtomicBool`）、JT9 は候補ごと、JT65 は全パスで候補ごと、Q65 は両方の同期の候補リストで。
予算が尽きればそれ以降のパスは飛ばす。

**予算は周期全体で1つ。** 早期デコードでは、周期はデコーダに何回かの呼び出し（FT8 の A、B、終了）で
届き、`SlotInput::budget` は呼び出しごとである。呼び出しのたびに締切を作り直すと、周期は配信ごとに
許容時間を得てしまい、3回とも打ち切られた周期は3スロットとして数えられる。`PeriodBudget`
（`decoder`、#626 / #627）はそのための会計で、呼び出し側が開いている周期ごとに持つ:
`PeriodBudget::share(period, mode, Some(0.02))` はそのモードのスロットの 2 %、`left()` は次の呼び出しが
使える時間（呼び出しの間、音声を待つ時間は数えず、ゼロを下回らない）、`finish(took, &result.budget)` は呼び出しを
記帳し、周期で最初に予算切れになった呼び出しでだけ `true` を返す。`within(start)`（`std` あり）は、その時刻に
始まる呼び出しの `BudgetCheck` である。ライブラリには時計が無いので、持つのは時間だけで、`Instant` の
無い環境では `left()` から述語を作る。例は型のドキュメントにある。

**予算と戦略は別のつまみである。** 周期を短くしても安くはならない: FT8 のスペクトログラムは
固定の 15 s、スロット FFT は固定の 192 000 点で、音声の長さによらない。毎回締切に収めたいなら
depth か戦略を選ぶ。予算は、それでも長引いた周期のためのもので、見つけたものは残る。

C では、デコーダを持つ全モードが `MFSK_CAP_BUDGET` を公開し、`mfsk_decoder_set_budget` を
受け付ける。`rows_subtracted` は `MfskBudgetReport` にある（[`BINDINGS.md`](BINDINGS.ja.md) §2.2）。

### 2.4 ストリーミング配信

`Decoder::decode_with(&slot, &|row: &Row<_>| …)` は、見つかるたびに各行を、呼び出しが
返す `SlotResult` とは別に配信する — 長いスロットが終わる前に何かを画面に出したい UI 向けである。
`AnyDecoder::decode_with` は同じコールバックを `Row<()>` で取る（`&|row: &Row<()>| …`、`row.decoded`、`row.detail`）。

配信順と重複排除の契約は**ここでは繰り返さない**: [`STREAMING.md`](STREAMING.ja.md) が
正式な説明である。一行でいえば: 逐次戦略は呼び出しが返す行をそのまま同じ順序で
配信し、並列戦略は完了順に配信し、返される行では既に重複排除済みの一時的な重複を
見せることがある。コールバックに渡される行は、周期の開始時点のハッシュ表で解決されたもの
で、返される行は同じ周期内で先に学習された呼出符号も見る。だから両者は違いうるので、
`RowDetail::delivery` が正確に対にする: コールバックの行はその周期の配信の中での自分の位置を、
返される行は自分がどの配信だったかの位置を持つ。FT8 の `SicEarly` では配信はチェックポイント
の順、A の行が先に来る（[§2.3](#23-早期デコードと計算予算））。

全モードが同じメソッドで同じ形を提供する。WSPR のそれは正確な契約ではなく並列の契約で
ある — [`STREAMING.md`](STREAMING.ja.md) §3b を参照。JTTY には `Decoder` が無く、音声呼び出しの
内側からコールバックで配信する: `jtty::rx::Stream::push(samples, &mut |update| …)`（と
`finish`）が呼び出し側のスレッドでそれを呼ぶ —
[§2.5](#25-extras-と-decoder-の外にあるプロトコル)。

### 2.5 Extras と `Decoder` の外にあるプロトコル

**Extras** は、本家に無く本ライブラリが足すものである。各モードの `Decodable::Extras` は、
そのモードが持つオプションだけを保持するので、そのモードに無いオプションは、実行時の
拒否ではなくコンパイルエラーになる（C ABI と `AnyExtras` は、同じ不一致を実行時に
`Unsupported` で返す）。Extras は `Clone + Default` で、`extras_mut()` または
`with_extras(..)` で設定し、周期の合間に変えてよい。

*フレーム系*（`Ft8Extras`、`Ft4Extras`、`Fst4Extras`）は次を共有する:

| フィールド | 型 | 既定 | 効果 |
|---|---|---|---|
| `tuning` | `Tuning<S>` | 全て `None` | ライブラリ独自の探索設定。`Depth` が決めたものを、**設定したときだけ**上書きする: `sync_min`、`max_cand`、`osd`、`strictness`（`DecodeStrictness`、[§6](#6-engine-プリミティブ)）、`strategy`。組込み（候補 15、1 パス）と tier-C スイープが使う |
| `ap_hint` | `Option<ApHint>` | なし | 本家の QSO 文脈 AP とは別の、自由形式の a-priori ヒント: skimmer の「DX を 1 局狙う」場合で、本家は QSO 文脈でしか表現できない。設定すると導出されたヒントを置き換える。コールサインは `CALL/P`（Type 2、`i3 = 2`）、`CALL/R`、ハッシュ `<CALL>`（標準局が非標準コールに返信するときに送るもの）でもよい。FT8 は `/P` を固定する（`ft8b` は固定せず、オプトインの `ft8var` が固定する）。FT4、FST4、Q65 は本家に合わせ、`/P` もハッシュも固定しない。`<>` のない `/1` や複合コールは何も固定しない（`docs/notes/APHINT_SLASH_HASH.md`）。両コールサインを固定する仮説は `rx_freq_hz` の 50 Hz 以内の候補にだけ走る（`ft4_decode.f90` / `ft8b.f90` は常に `nfqso` を持つ） |
| `grid_rr73` | `bool` | `false` | 標準メッセージ末尾の `RR73` を、WSJT-X 3.2 まで（およびそのコードを使うプログラム）が送る形、つまりグリッド `RR73`（フィールド 32373）としても待つ。パッカと AP が使う 3.3 の応答 32403 に加えて、`iaptype` 6 が走る所に a-priori 仮説を 1 つ追加し（pass id 13、10 の直後。rc1 で `mrr73` が固定するもの、`ft8b.f90:47`。`ap_hint` でも同じ）、FT8 では a7 と a8 のリストにメッセージを 1 つ追加する。その形で送るのは `EncodeOptions::grid_rr73`（`Pack77Options::grid_rr73`）。オンエアで実際に送られている形の計測: issue #781 |
| `eq` | `EqMode` | `Off` | `Off` / `Local`。探索ではなく**入力音声**の性質である |
| `filter` | `MessageFilter` | `Default` | メッセージの受理、[§2.6](#26-メッセージの受理) |

さらにモードごとに:

| extra | 対象 | 効果 |
|---|---|---|
| `Tuning::strategy` | FT8: `Ft8Strategy::{SinglePass, SicRounds(n), SicEarly}`、FT4: `Ft4Strategy::{SinglePass, SicRounds(n)}`、FST4: `Fst4Strategy::SinglePass` | `match` で振り分け、モードごとに monomorphize される enum なので、選ばれない戦略はコストがゼロ。`SicRounds(n)` はフラットな逐次干渉除去（n は 1..=3 に丸める）で、FT8 では簡略版（ラウンド間の再減算がないので、はるかに強い信号の近くでは `SicEarly` に劣る。ft8_lib の実録音 22 本で `jt9` の 401 件中 `SicEarly` 400 件に対し 388 件、混雑した合成信号 902 個で 862 個に対し 837 個）、`SicEarly` はチェックポイントエミュレーション（`jt9 -d2/-d3`）で、3 チェックポイント固定の構造。FT4 に `SicEarly` は無く、FST4 に減算は無い（本家に無いことをそのまま写している） |
| `a7` | FT8（`bool`、オフ） | WSJT-X の **a7** リスト復号（`ft8_a7.f90`）。このデコーダ自身の周期 *n* − 2（同じ系列の 1 周期前）の復号結果を入力にする（`SlotInput::period` が要る）。その各組が次に送りうるメッセージを、前回の周波数と DT で照合する（pass id 30） |
| `sniper` | FT8（`Option<Sniper { search_hz }>`、250 Hz） | 下記の roofing filter モード。`rx_freq_hz` が要る |
| `noise_blanker` | FST4（`Option<NoiseBlanker>`） | WSJT-X の **NB**（`blanker.f90`）: スロット FFT の前に最も大きいサンプルをゼロにする。`Percent(n)` は `n` % を消す（0..=25）。`Sweep { step, ftol_hz }` は 0、step、… 20 % でデコードし、0 より上のレベルは `rx_freq_hz` の `ftol_hz` 以内でだけ行う（最大 21 回のデコード）。WSJT-X の既定の NB 0 % と同じくオフ |

**独自の候補を渡す: `Decoder::<Ft8>::decode_candidates(&slot, &[Ft8Candidate])`。** 置き換わるのは探索だけで、その後は何も変わらない。各候補は `decode()` と同じ
精密同期（±2.5 Hz、±50 ms: これより外れた候補は復号されない）、ハード同期ゲート、LLR 変種、BP、OSD、AP、減算、重複除去、SNR を通り、`coarse_sync` が見つけた
候補を渡せば行は bit 単位で同じになる。`SicRounds(n)` 戦略では、ラウンド 0 がリストを復号し、以降のラウンドは**残差上で新しい探索をせずに**、まだ復号が乗って
いない候補を試す。重複除去は呼び出し側の仕事（リストは探索の 4 Hz / 40 ms の抑制を通らない。重複は時間を食うだけ）、有限でない候補や帯域・周期の外の候補は捨て、
リストの先頭から `Tuning::max_cand` 件までを（全ラウンド合わせて）与えた順に試し、a7 / a8 リスト復号は前の周期に対して従来どおり走り、その周期の a7 リストは置き換えない。`SicEarly`（`Depth::Normal` と `Deep` の既定）は各チェックポイントに探索を持ち、
sniper は独自の窓を持つので、どちらも `CandidatesError::UnsupportedStrategy` を返す。`tuning.strategy` を `SinglePass` か `SicRounds(n)` にする。**`decode_candidates_after(&slot, &candidates, &known)`** は、別のデコーダが既に `known`（`DecodeResult`、`Row` の `native`）を復号した周期向けの同じ入口で、`known` はラウンド 0 の前に、精密化した位置で全サンプルレートで引かれ、再び返されない（`SicRounds(n)` のみ）。用途: 安価な
自前の探索（`decode_block` の cells フロー、外部のスキャン）を候補生成器にし、それが失敗した候補にだけ faithful の復号を使う。60 スロットのコーパスでは cells フローの
`p0_late`（`jt9` の 1 338 件中 1 169 件）に faithful の 10 候補を足すと、Normal の約 3 分の 1 のコストで 1 226 件に届き、cells の復号を引いた後の 30 + 30 候補では 1 277 件（Normal 1 245、Deep 1 299）、Deep の 44 % の時間になる（`docs/notes/PI3_JT9_GAP.md` §15-16）。
`decode_block` の cells フローと同様、ホスト / 組込み計測用の入口で、`AnyDecoder` と C ABI には出さない。

**sniper モードを sniper モードにしているのはヒントではなく窓である。** `Sniper` は探索を
`rx_freq_hz` の ±`search_hz` に絞る。これが存在するのは、オペレータが送受信機の
*アナログ* roofing filter を絞り — Yaesu FTDX101MP と FTDX10 が約 500 Hz の代表例 — 搬送波
が既知の局に向けたからである。届く音声は既に帯域制限されており、デコーダはハードウェアに
合わせているだけである。`eq: EqMode::Local` は、そのフィルタのスカートが通過帯域に付ける
傾きを平坦にする。**FT8 だけ**であり、汎用の「既知の 1 局を狙う」便宜機能ではない: それは
広帯域経路の `ap_hint` で、FT8・FT4・全 FST4 サブモードが持つ。FT4 と FST4 の sniper
エントリポイントは 2026-09-13 まで存在したが削除した: 広帯域経路がここでの全モードの
主経路であり、sniper 無しで WSJT-X に忠実でないなら、それは広帯域経路のバグである。
理由は [`DESIGN_RATIONALE.md` §6](../notes/DESIGN_RATIONALE.md#6-wide-band-is-the-main-path)。

```rust
use mfsk_core::decoder::{Decoder, DecodeParams, Sniper};
use mfsk_core::engine::equalize::EqMode;
use mfsk_core::engine::tx::{message_to_tones, synthesize_i16};
use mfsk_core::ft8::Ft8;
use mfsk_core::msg::ApHint;
use mfsk_core::msg::wsjt77::pack77;

let msg77 = pack77("CQ", "JA1ABC", "PM95").unwrap();
let tones = message_to_tones::<Ft8>(&msg77);
let frame = synthesize_i16::<Ft8>(&tones, 12_000, /* freq */ 1000.0, /* amp */ 20_000);
let mut audio = vec![0i16; 180_000]; // 15 s @ 12 kHz
let start = mfsk_core::engine::tx::tx_buffer_start::<Ft8>(12_000); // 6000
audio[start..start + frame.len()].copy_from_slice(&frame);

let mut decoder = Decoder::<Ft8>::new(DecodeParams::for_band((200.0, 3_000.0)).rx_freq(1000.0));
let extras = decoder.extras_mut();
extras.sniper = Some(Sniper::new(250.0));
extras.eq = EqMode::Local;
extras.ap_hint = Some(ApHint::new().with_call1("CQ").with_call2("JA1ABC"));

let result = decoder.decode(&mfsk_core::decoder::SlotInput::i16(&audio));
assert!(!result.rows.is_empty(), "roundtrip must decode");
for row in &result.rows {
    println!("{:7.1} Hz  {}", row.decoded.freq_hz, row.decoded.text);
}
```

戦略拡張はファントムデコードの出どころである（[§2.2](#22-decodeparams-と-depth)）。
`Tuning::strategy` と `a7` は既定外のコード経路である。

*WSPR・JT9・JT65* は `WsprExtras`、`Jt9Extras`、`Jt65Extras` を取る。3 つとも
`search: SearchTuning`（`time_tolerance_early_sec`、`time_tolerance_late_sec`、
`score_threshold`、`max_candidates`。いずれも `Option` で、ブロックの帯域を載せた
モードの `default_search_params()` の上に重なる）を持つ。JT9 はこの 4 つのどれも読まない。
JT9 のスキャンは `jt9` のもの（`sync9` と `jt9_decode.f90` のビンのループ）で、ラグの範囲と
`ccflim` のゲートは本家で固定されている（#726）。JT9 は `low_sidelobes`（既定 `false`。`jt9` と同じ）を加える。
`sync9` が採点するスペクトルに Nuttall 窓を掛ける、WSJT-X v3.3.0-beta11 の Low sidelobes 設定（`jt9 -l`）である。WSPR は depth のものを上書きする
`max_cycles_per_bit` を足す（10000 は `wsprd` 自身の既定で、GUI の Normal と Deep は速度の
ため 500 に下げる。実測: WSJT-X の golden では 500 だと −23 dB の G8VDQ を失い、10000 だと
復号する）。JT65 は `chase: Option<ChaseParams>` を足す（既定では Chase デコーダの試行回数は
depth の `nvec`）。

*`wsprd` 互換（WSPR）。* `WsprExtras` の残りは `wsprd` のオプションに対応し、それぞれ `Option` で、`Some` のとき depth の
マッピング（`-qB` / `-C 500 -o 4` / `+ -d`）のその設定だけを置き換え、他は変えない: `passes`（`npasses`、`wsprd.c:825`。
`-B` は 2、`-s` は 1）、`subtraction`（`-s` で off）、`jitter`（`-q` で off）、`more_candidates`（`-d`）、
`osd: Option<WsprOsd>`（`-o n`、`wsprd.c:826,1422`。`WsprOsd::Off` は OSD なし、`Wsprd(0..=5)` は全パス・全ラングで `osdwspr` を
その深さで実行し、コールサイン表にあるものだけを受理する、`wsprd.c:1462-1468`、5 を超える深さは 5。既定の `Crate` は depth 自前の
最終パスの order-2 OSD で、`wsprd -o 0..5` のどれとも一致しない）、`freq_span_hz`（`fmin` / `fmax`、`wsprd.c:781`、`-w` は ±150。
候補を `wsprd` の順で選ぶ指定も兼ねるので、`search.max_candidates` は、このとき強い順の N 個ではなく、周波数順の先頭 N 個のスペクトル
ピーク、その後に窓、の意味になる）、`dial_error_hz`（`-e`。窓を 1 回だけずらす（WSJT-X v3.3.0-beta11 と同じ。beta6 の `wsprd.c:1172-1176` はパスごとにもう一度ずらしていた）。
`freq_span_hz` が未設定なら `wsprd` の ±110 Hz の窓を意味する）、`fano_bias`（`-z`、既定 0.45）、`wsprd_gates`。減算するのは、どのモードでも**復号したビット列**の信号である（WSJT-X v3.3.0-beta11 と同じ。beta6 の `wsprd` は
*表示テキスト*から作り直していたため、表にない Type 3 は誤った符号語として減算されていた。それを再現する `replica_from_text` は削除した）。`wsprd_gates` は、量子化したソフトシンボルに対する `wsprd` の
RMS ゲート（`wsprd.c:1400-1408`）、表示の 2 つの制限（11〜12 文字のハッシュ化コールサインは表示しない。減算が有効なとき、`wspr_pack_message` が拒むテキストの Type 1/2 の復号は、減算も表示もしない）、重複規則（同じコールサイン文字列で 4 Hz 以内、最大 50 件、`wsprd.c:1506-1516`）をこのクレート自前の
ものの代わりに使う。`WsprExtras::wsprd()` は全フィールドを素の `wsprd` の既定にするので depth は効かなくなり、`with_*`
ビルダーが 1 つずつ変える。`WsprResult` は `wsprd` が表示・保持する値も持つ: `sync`、`pass`、`blocksize`、`jitter`、`decode_type`、
`nhardmin`、`cycles`、`metric`、`f1_hz`（4 トーンの中心の 1500 Hz からのオフセット、`wsprd` の `f1`）。`Decoder::state()` /
`state_mut()`（モードに対して汎用。最も侵襲の小さいアクセサ）で `WsprState` に届き、その `table_mut()` が `WsprCallsignTable` で、
`from_hashtable_txt` / `to_hashtable_txt` が `wsprd` の `hashtable.txt`（`wsprd.c:1051-1060,1637-1645`）を読み書きし、`iter()` が
一覧する。`wsprd -H` は、どちらもしない呼び出し側である。`wspr::wsprd_fmt`（`std`）は stdout の行、`ALL_WSPR.TXT` の行、
`wspr_spots.txt` の行を `WsprResult`、ファイルの日付と時刻、MHz のダイヤル（`-e` では `dialfreq - e * 1e-6`）からバイト単位で
一致して整形する（`wsprd.c:1577-1594`）。`in_wsprd_order` は `wsprd` と同じ順に並べる。v3.3.0-beta6 に対してバイト一致: golden の
全オプション組と、表を事前に読み込んだ `-o 0..5`、および Type 3 の置き換え信号・13 バイト制限・`-B -e` の合成録音
（`tests/wsprd_parity.rs`、`docs/notes/WSPRD_PARITY.md`）。

**WSPR** はスロットを wsprd と同じ 375 Hz ベースバンドにデシメートし、そこで wsprd 自身の
粗探索と 3 回のデコードパスを走らせる。共有の FT 系パイプラインとはステージ構成が異なる。
ただし内部で使っている FEC (`ConvFano`) とメッセージコーデック (`Wspr50Message`) は
`Wspr: Protocol` の関連型として宣言済みで、抽象の枠組みからは外れていない — スロット
レベルのデコーダだけが違う。デコーダの表は、前のスロットの Fano 復号が確認した局を OSD が
再び見つけられるようにする。これが `wsprd` が自身のサンプルファイルで −25 dB の W3BI に
届く仕組みである。

```rust
# #[cfg(feature = "wspr")] {
use mfsk_core::decoder::{DecodeParams, Decoder, SlotInput};
use mfsk_core::msg::WsprMessage;
use mfsk_core::wspr::Wspr;
use mfsk_core::wspr::tx::synthesize_type1;

// WSPR Type 1 フレームを合成する（120 s @ 12 kHz スロット）。
let samples_f32 = synthesize_type1("K1ABC", "FN42", 37, 12_000, 1500.0, 0.3)
    .expect("valid message");

let mut decoder = Decoder::<Wspr>::new(DecodeParams::for_band((1400.0, 1600.0)));
let result = decoder.decode(&SlotInput::f32(&samples_f32));
assert!(!result.rows.is_empty(), "roundtrip must decode");
for row in result.rows {
    let d = row.native; // WsprResult
    match &d.message {
        WsprMessage::Type1 { callsign, grid, power_dbm } => {
            println!("{:7.2} Hz  {:+.0} dB  {} {} {}dBm", d.freq_hz, d.snr_db, callsign, grid, power_dbm);
        }
        WsprMessage::Type2 { callsign, power_dbm } => {
            println!("{:7.2} Hz  {:+.0} dB  {} {}dBm", d.freq_hz, d.snr_db, callsign, power_dbm);
        }
        WsprMessage::Type3 { .. } => {
            // `<K1ABC> FN42LX 37` when this decoder has heard the call (`hashed_call`),
            // `<...> FN42LX 37` when not: the text `wsprd` prints.
            println!("{:7.2} Hz  {:+.0} dB  {}",
                     d.freq_hz, d.snr_db, d.message.render(d.hashed_call.as_deref()));
        }
    }
}
# }
```

**JT9** と **JT65** は同じ形である: `Decoder::<Jt9>` と `Decoder::<Jt65>` に、60 秒周期の
`SlotInput::f32`（または `i16`）を渡す。JT9 は `rx_freq_hz` があれば、本家の Rx 周波数パスも
`tol_hz`（既定 50 Hz）の範囲で走らせる。どちらも 72 ビットメッセージを `jt9` が表示する形のテキストで返す:
標準・複合コール（`CQ PJ4/K1ABC FK52`）・自由文のいずれも同じ扱いである（`Jt72Message::{Standard, Compound,
FreeText}`）。どちらも全ゼロの符号語（`000AAA 000AAA RA90`）を報告しない。これは無音を
Reed-Solomon または Fano で復号すると出てくるものである。JT65 は `decode65b.f90` と同じく `0L6MWK` のバーストも空白にする。

```rust
# #[cfg(all(feature = "jt9", feature = "jt65"))] {
use mfsk_core::decoder::{DecodeParams, Decoder, Depth, SlotInput};
use mfsk_core::{Jt65, Jt9};

let jt9_audio = mfsk_core::jt9::tx::synthesize_standard("CQ", "K1ABC", "FN42", 12_000, 1500.0, 0.3)
    .expect("pack + synth");
let mut jt9 = Decoder::<Jt9>::new(DecodeParams::for_band((200.0, 4_000.0)).depth(Depth::Deep));
assert!(!jt9.decode(&SlotInput::f32(&jt9_audio)).rows.is_empty(), "roundtrip must decode");

let jt65_audio = mfsk_core::jt65::tx::synthesize_standard("CQ", "K1ABC", "FN42", 12_000, 1270.0, 0.3)
    .expect("pack + synth");
let mut jt65 = Decoder::<Jt65>::new(DecodeParams::for_band((200.0, 4_000.0)));
let result = jt65.decode(&SlotInput::f32(&jt65_audio));
assert!(!result.rows.is_empty(), "roundtrip must decode");
for row in result.rows {
    println!("{:7.2} Hz  {:+.0} dB  {}", row.decoded.freq_hz, row.decoded.snr_db, row.decoded.text);
}
# }
```

JT65 の Chase 探索（`jt65::chase`、issue #169）は WSJT-X の stochastic Chase デコーダ `ftrsdap`
の忠実な移植（マジックナンバーも含む）。AWGN スイープでは 50% 交差を −22.5 dB から −23.5 dB に
下げ、その代わり即座に復号できない候補ごとに最大 `ChaseParams::max_trials` 回の RS 試行を払う。

**JT65 の averaging**（`params.averaging`、`ndepth & 16`。`jt65::averaging`、
`jt65_decode.f90` の `avg65` の移植）。単一周期で復号できなかった候補は保存される: 周期、DT、
周波数、63 × 64 のシンボル電力を、デコーダごとに最大 64 周期。同じ偶奇の保存済み周期のうち、
DT が 0.2 秒以内、周波数が `tol_hz`（既定 50 Hz）以内のものを合算し、2 周期以上あれば、
その和を 1 周期の場合と同じに復号する（Chase 探索。確率は `s1/psum` なので、和を
再スケールする必要はない）。毎回の呼び出しで `SlotInput::period` が要る（無ければ平均しない）。
`clear()` で保存した周期を忘れる。σ = 2.0 の雑音では、単一周期はどれも復号できず、
6 周期目の和が復号する
（`tests/decoder_depth.rs::jt65_averaging_decodes_what_no_single_period_does`）。
未移植: JT65B/C の平滑化ループ（`ismo`）と `nflip`。`deep_search`
（`ndepth & 32`）は `hint65`（v3.3.0-beta1）を動かす。Chase が落とした候補を、
`Jt65Extras::known_calls`（最大 10 000 件）の各局について `MYCALL CALL GRID` と
`CQ CALL GRID`、DX 局について `MYCALL HISCALL` と 63 種のレポートに照合する。
最良メッセージが別メッセージの最良に `2.0 - 0.1 * aggressiveness` 以上の差を
つけたとき採用する。標準メッセージのみ（自由文・複合コールは対象外）、単一周期のみで
平均化経路には掛けない。`jt65sim` コーパスでは最下段（-25 dB）が 0/20 から 20/20 になる
（Chase のみ: -22 dB まで 20/20）。局が入っていない辞書での 300 ファイルに
ファントムなし、雑音 200 周期は既知局 1 000 件で 0 件（10 000 件で 1 件）。
`docs/notes/BENCHMARKS.md`。

**既知の位置でのデコード。** 呼び出し側が既に持っている `(start_sample, frequency)` でのデコードは探索ではない。
WSPR、JT9、JT65、Q65 のそれぞれに関数があり、位置は共通の型 `engine::alignment::Alignment { start_sample,
freq_hz }` で渡す（`SyncCandidate` は探索の*結果*であり、別物）。オプションは、`.decode()` で終わるビルダーではなく、
`#[non_exhaustive]` な設定構造体のフィールド（`new(at)` とビルダーメソッド）である:

| モード | 呼び出し | オプション |
|---|---|---|
| WSPR | `wspr::decode_candidate(WsprInput, &WsprCandidate)`。`WsprInput::audio(samples, rate)`、または既にデシメート済みのベースバンドなら `::baseband(idat, qdat, rate)` | `drift_hz`、`nblocks`、`confirmed(&WsprCallsignTable)`、`refine_drift`: スキャンのパスが候補ごとに設定するつまみ（ボードの候補ループがこれ） |
| JT65 | `jt65::decode_candidate(audio, rate, &Jt65Candidate)` | `Jt65Strategy::{Hard, Erasures(&[0, 8, 16, 24, 32]), Chase(ChaseParams)}` |
| JT9 | `jt9::decode_candidate(audio, rate, &Jt9Candidate)` | 今はなし（候補は `Alignment` そのもの） |
| Q65 | `q65::decode_candidate::<P>(audio, rate, &Q65Candidate)`。前方にだけ読めるストアからは `q65::decode_candidate_streamed::<P>(&mut impl PcmSource, rate, &Q65Candidate)` | `ap_hint`、`pileup`、`ap_list`、`fading(model, b90_ts)`、`hash_table`。優先順位は `ap_list`、次に `fading`（`ap_hint` 付き）、次に `ap_hint`、最後に素のデコード |

**前方にだけ読めるソースからの Q65**（`engine::source::PcmSource`: SD カード。スライスなら `SliceSource`）: `decode_candidate_streamed`
は、音声を保持せずに同じ結果を返す（12 kHz の `f32` で、30 秒なら 1.4 MB、300 秒なら 14 MB）。1 シンボル分の `nsps` サンプルずつ
（`i16 / 32768` として）読み、素の復号・AP ヒント・AP リストは狭い行 63 本（16 KB）を保持し、フェーディングのメトリックは広い行を
`fec::qra::FastFadingStream` へ流して、広帯域スペクトログラム全体（サブモード A で 80 KB、E で 322 KB）の代わりに `63 x 64` の
メトリック（サブモードによらず 16 128 B）を保持する。ほかにシンボル長に比例して保持するものがある: 1 サンプルあたり約 14 バイト（窓と FFT の
バッファ）と FFT のプラン（30 秒で 50 KB、60 秒で 100 KB、300 秒で 580 KB）、および intrinsics（16 KB）。つまり、広帯域スペクトログラムに
対する節約は、シンボルが短いときだけ実際にあり、音声に対しては常に大きい。失敗する候補は、63 のデータシンボルを前方に 1 回掃引する費用で済み、復号できた候補は、SNR のために、先頭から 85 シンボル全部を
もう 1 回読む。素・ヒント・リストの復号は、スライスのそれとビット単位で同じ（メッセージ、周波数、時刻、SNR、フラグ）。フェーディングは
`FastFadingStream` の浮動小数点の丸めの範囲で同じ（試した全ケースで、メッセージ、時刻、SNR は同じ）。メモリの数字は型から導いたもので、
ターゲットでの実測ではない。候補を見つける粗探索は、まだスロット全体のスペクトログラムで、ストリーミングしていない。
（SNR には、音声を 3 回目に読んで広帯域スペクトログラムを作り直すフォールバックがあるが、復号できる入力でそこに達するものは見つかっていない。）

**ソースからの粗探索**（`q65::search::coarse_search_streamed(src, rate, nominal_start, &SearchParams, max_drift, bands)`）:
全体を持つ探索は、スロット全体のスペクトログラム（Q65-30A の 12 kHz で 793 行 × 1 800 ビン = 5.7 MB、60A で 11.4 MB）を作る。
あるビンの同期の曲線は、そのビン自身の列（と、ドリフト探索なら両側 `max_drift` 列）だけを読み、ほかのビンは読まないので、探索は帯域ごとに
行える: `bands` 回の前方掃引のそれぞれが 1 帯域の列だけを保持する（`n_time x (帯域 + 2 * max_drift)` 個の float。200〜3 000 Hz の列は
30A で 2.7 MB、60A で 5.3 MB で、16 帯域・32 帯域でそれぞれ約 170 KB）。候補は全体を持つ探索とビット単位で同じ（開始位置、周波数、スコア、
ドリフト）: 合成スロットで 1・5・列数より多い帯域、ドリフト探索あり・なしで、実録音 2 本（候補 47 件）。費用は FFT が `bands` 倍（1 掃引あたり
`nsps` 点の FFT が 793 回）、音声の読みも `bands` 倍で、FFT のバッファ（8 B × `nsps`、300A で 330 KB）は `bands` によらない下限である。
これは信号のありかを見つける。スキャンの周波数・時間のずらしのグリッドと b90 のはしごはストリーミングしていないので、候補の位置が
`decode_candidate_streamed` に渡すものになる（実録音の 10 GHz は、粗探索の位置そのものでは復号できない）。数字は型から導いた値で、
ターゲットでの実測ではない。

**この 4 モードの `SniperRequest` は非推奨**（0.17.0 から。上の関数を呼ぶので、デコードは 1 つ）:
`SniperRequest::new(audio, rate, start, freq)` は、候補の `Alignment::new(start, freq)` になる。WSPR の
`::baseband(..)` は `WsprInput::baseband(..)`、`.drift(d)` は `.drift_hz(d)`。JT65 の `.chase(..)` /
`.erasures(..)` は `Jt65Candidate` の同名のメソッド。Q65 の `.on_result(cb)` に対応するものはない（戻り値と
同時に 1 回呼ばれるだけだった）。どのオプションも、効く条件のテストで固定してある（`docs/notes/DECODE_CANDIDATE.md`）。Q65 の `pileup` と
`hash_table` は `tests/q65_pileup_flag.rs` と `q65::rx` の `sniper_hash_table_resolves_hashed_callsign`
が固定しているが、これらは `SniperRequest` 経由なので、`SniperRequest` と一緒に移す必要がある。`Alignment` は
4 つのモジュールのそれぞれから再エクスポートされている。

**Q65** は 10 個のサブモード ZST で、それぞれ `Decoder<Q65a30>` などになり、最も豊富な
extras（`Q65Extras`）を持つ:

| フィールド | 既定 | 効果 |
|---|---|---|
| `search` | — | 上と同じ `SearchTuning` |
| `ap_hint` | なし | フレーム系と同じ自由形式のヒントで、QSO 文脈のパス（§2.2）を置き換える。**各候補をまず AP なしで試し**、次にヒント付きで試す。`q65_decode.f90` の `ipass` ループと同じ順で、1 回のヒント付き走査が、plain 走査とヒント付き走査を合わせた結果を返す（`Q65Result::ap` がどちらでデコードしたかを示す。#555 以降） |
| `ap_list` | 空 | AP リスト復号のための候補コードワード（`Vec<[i32; 63]>`）。`station` と `qso` からデコーダが作るリストの代わりになる |
| `callers` | なし | `Q65Callers`、聞こえたコンテスト局（`q65_hist2`）。`Contest::GridExchange` のときリストに加わる |
| `pileup` | `false` | Q65 Pileup（WSJT-X 3.2）: Pileup モードの局は、相手の直前の送信を受信できたことを予備の 78 ビット目で知らせる。`Q65Result::copied_last_tx` がそれを報告し（WSJT-X は行に `#` を付ける）、`encode_channel_symbols_flagged` / `synthesize_standard_flagged_for` で送れる。`pileup` を有効にすると、両方の呼出符号を指定した `ap_hint` がこのビットを 0 に固定せず自由にするので、フラグ付きの応答にも一致する。`ap_list` のテンプレートは `q65_set_list.f90` と同じくビットを立てない |
| `max_drift` | `0` | WSJT-X の Max Drift（0..50 ビン）。同期探索で、フレーム全体にわたる最大 `max_drift` ビンの直線的なトーンのドリフトを試し（`q65_ccf_22`）、グリッドデコードで見つかったドリフトを取り除く（`q65_loops` の `twkfreq`）。周波数ビンあたりの探索コストは通常の `2*max_drift+1` 倍。WSJT-X は有効な間、探索窓を Rx ± F Tol に絞るので、`band_hz` も同じように絞ること。通常と `ap_hint` のスキャンだけ |
| `fading` | なし | `(FadingModel, b90_ts)`: 呼び出し側が選ぶモデルによる高速フェージング指標。ドップラー拡散チャネル（マイクロ波 EME、10 Hz 以上の拡散）向け |

どのフロントエンドが走るか（`q65/decode_request.rs`。`.decode()` は
`ap_list > fading (+ ap_hint) > ap_hint > plain` の順で解決し、`ap_list` と `fading` は
エンジン内で排他）。Q65 の `Decoder` には、ブロックによって選ばれる 3 つの経路がある:

| 状況 | 戦略 | 方法 | 閾値の利得 |
|---|---|---|---|
| 既定のスキャン | `(Δf,Δt,b90)` グリッド + Lorentzian フェージング BP、労力は [§2.2](#22-decodeparams-と-depth) の depth | 何も設定しない | WSJT-X 忠実な既定 |
| コールサインやレポートが既知、地上波 | AP ヒント BP | `extras.ap_hint` | 約 2 dB |
| ドップラー拡散チャネル | 高速フェージング指標 + BP | `extras.fading` | 拡散チャネルで 5–8 dB |
| コールサイン対は既知、QSO 状態は無し | AP リストのテンプレート照合 | `extras.ap_list` | 約 3 dB |
| コールサイン対と受信周波数が既知（WSJT-X の q3） | 受信周波数付近にあるリストの全メッセージの 85 シンボル sync を取り、そのあとリスト復号 | `station`（＋ `qso`）と `rx_freq_hz`（＋ `tol_hz`）、または `rx_freq_hz` と `extras.ap_list` | `q65sim` Q65-30A、−24 / −26 / −28 / −30 dB の各レベル 20 ファイル: 20 / 20 / 7 / 2、`jt9 -3 -d 1` も同じファイルで同じ |
| 複数周期にまたがる微弱・電離層散乱信号 | シンボルスペクトルの移動平均（`averaging`） | `params.averaging = true` と連続する `SlotInput::period` | 単一周期のどの戦略でも取れない信号を拾う |

**Q65 の平均**は、別個のリクエスト（0.12 の `MultiPeriodRequest`）ではなくデコーダの状態
である: `averaging` を有効にすると、各周期が移動平均（`s1a`、重み `1/min(navg, 4)`。
直近 `decoder::MAX_AVERAGED_PERIODS` = 8 周期を保持し、それより古いものの重みは
`0.75^8` ≈ 10 % 以下）に加えられ、`period` に欠落があるか `None` だと平均はやり直しになる。
流れは `q65_decode.f90` のとおり: `iavg=1` の `s1a` 上の q3 復号、次に `iavg=2` として
`s1a` 上で `q65_ccf_22` と `q65_dec_q012`（受信周波数）、そして `s1a` の候補を、**その周期の
音声**に対する `q65_loops` で復号する（本家のループは平均ではなく単一周期を見る）。受信周波数が
なければ候補だけが走る。平均経路が取るのは探索チューニング、受信周波数、AP ヒントと
リスト / q3 で、`fading`・`pileup`・`max_drift` は取らない。crate 独自の 2 段（既定オフ）は
`extras.averaged_ap_list`（周期をまたいで平均した狭帯域エネルギー上の AP リスト復号）と
`extras.averaging_ladder`（その上のフェージング・通常 BP）で、下記参照。

**`q65_dec0` への crate の追加**（`Q65Extras`、すべて `false` = 本家の流れ。
`MfskExtras::q65_options`、`MFSK_Q65_*` も同じ）: `unsmoothed_sync`（#551: 平滑化しない
スペクトログラム上の最初の同期。AWGN で D/E が 0.8〜3.6 dB 上、スプレッド下では差なし）、
`admit_sync_peak`（#552: 同期曲線の最高点を SNR 6 未満でも候補にする）、`averaged_ap_list`、
`averaging_ladder`。同じファイルでの `jt9` b13 との比較は `Q65_BENCHMARK.md` の
「The receiver as `q65_dec0`」。`max_candidates` の既定は `q65_ccf_22` の `maxcand` と同じ 20。

**Q65 の q3 リスト復号。** `rx_freq_hz` とリスト（`station` と `qso` から作るか、
`extras.ap_list`）があるとき、`tol_hz`（既定は `jt9` CLI と同じ 10 Hz）は WSJT-X の q3
デコードである。受信周波数の F Tol 以内で、リストの各メッセージの 85 シンボル全部を使って
同期を取り（`q65_ccf_85`）、高速フェージング指標で `b90` を掃引しながらリスト復号する
（`q65_dec_q3`）。これを最初に実行し、その後で帯域の残りをスキャンする。`max_drift` 50 の
ときは、受信周波数で何も復号できなければ、そこで見つかったドリフトを取り除いたスペクトル
でもう一度実行する（"w3sz" の段階 5）。**`ap_list` が現れるすべての箇所が 1:1 移植というわけ
ではない**（issue #522）: 本家のリスト復号は常に受信周波数を条件とする q3 としてしか動かない
ので、`rx_freq_hz` を付けない `extras.ap_list` は crate 独自の候補ごとの AWGN 指標による
テンプレート照合で、本家に対応物は無い — 意図的な拡張であり忠実性のギャップではない。

`q65::Q65History` は WSJT-X の `q65_hist` で、アプリケーションが保持する。
デコードのたびに `.record(&result)` で記録し（最新 100 件を保持）、
`.lookup(rx_freq_hz)` は 10 Hz 以内の最新のデコードから DX コールを返す
（メッセージにグリッドがあればグリッドも返す）。WSJT-X は DX コール未入力で
手動の Decode Again を行ったときにこれを使い、オペレータがコールを入力しなくても
フル AP リスト（`standard_qso_codewords`。`extras.ap_list` に渡す）を作る。
`q65::Q65Callers` と `contest_codewords` はコンテストモード版である
（`q65_hist2` / `q65_set_list2`）。グリッド付きで呼んできた局を最大 50 局、
アプリケーションが保持する（`record(freq, msg, now)`、`expire(now)`）。
そこから、各局について `MyCall Caller Grid` / `R Grid` / `RRR` / `RR73` /
`73` を 78 ビット目なしとありの両方で作ったフル AP リストを作る。

**Q65 の各フロントエンドが何をするか。** Q65 は、1 つの FEC フレームに複数の受信系統で
迫れる唯一のモードで、各系統は実行時間と、それぞれ別の伝搬路の病理とを引き換えにする:

- **既定のスキャンは素の Bessel パスではない。** 何も設定しないと、各粗探索候補は
  fast-fading メトリックと `FadingModel::Lorentzian` による `(Δf, Δt, b90)` グリッド探索を
  通る（`q65_loops.f90`、`q65_dec_q012`）。WSJT-X の自動デコーダと同じで、あちらもスキャンで
  素の AWGN パスは走らせない。素の Bessel-I0 メトリックに続けて QRA 符号上で確率伝搬を行うのは、
  既知の位置でのデコードである `q65::decode_candidate` を何も設定せずに呼んだときである。
  つまり「AWGN」と「fast-fading」は 2 つの入口（既知の位置かスキャンか）の名前であって、
  伝搬路で選ぶ 2 つのフロントエンドではない。`fading` は `(model, b90_ts)` を明示的に選ぶためにある。
- **`ap_hint`** は BP の前に、既知のビット位置で内在確率を固定する。正しいヒントは BP の
  固定点を真に近づけ、誤ったヒントは誤デコードよりも収束しないことが多く、残りは CRC が捕まえる。
  約 2 dB。
- **`fading`** は Bessel のフロントエンドを、広がりを考慮したもの（`Gaussian` か
  `Lorentzian`）に置き換える。`b90_ts` は広がりの帯域幅とシンボル周期の積で、AWGN に近ければ
  約 0.05、中程度で 1.0、厳しければ 5.0 以上。マイクロ波 EME には必須である（月の秤動で各トーンが
  10–60 Hz に広がる）: WSJT-X の `samples/Q65/60D_EME_10GHz/` はこれでデコードでき、Bessel の
  フロントエンドでは 1 つもデコードできない。広がった伝搬路で 5–8 dB。
- **`rx_freq_hz` なしの `ap_list`** は BP を走らせない: 候補符号語（フル AP リスト、
  `standard_qso_codewords`）をそれぞれ軟判定観測に照らして採点し、サイズ補正した閾値を超える
  最良のものを採るか、何も採らない。QSO の状態がなく既知のコール対だけがある場合のためで、
  −25 dB（公表されている Q65-30A の閾値より 1 dB 下）で 6 フレーム中 6、素の BP は 6 中 0。
  約 3 dB。この形はこのクレート独自である（上記）。
- **すべてのリストデコード**（スキャン、sniper、平均化、q3）は、`plog > PLOG_MIN`（−242）かつ
  メッセージが全ゼロでないときだけ受理する。`q65_dec1` と同じである。サイズ補正した閾値
  （約 −256）だけでは、Q65-60B の対流圏散乱ゴールデンで誤った符号語を通していた。

**Q65 の時間窓と EME 遅延。** `default_search_params()` は公称開始の
-1.0 .. +1.0 s を探索する。WSJT-X の GUI と同じである（`q65.f90` の
`lag1`/`lag2`）。`eme_delay` は "Decode at 52 s" の EME 遅延に当たり、月面反射の往復分
として後ろ側の端を +5.5 s（Q65-15 は +4.0 s）に広げる。`dt_sec` は公称開始からの値である。

```rust
# #[cfg(feature = "q65")] {
use mfsk_core::decoder::{DecodeParams, Decoder, Depth};
use mfsk_core::q65::Q65a30;

// QSO 中の Q65-30A 局: Rx 周波数と許容幅が q3 リスト復号の条件になり、
// 平均は毎回の呼び出しで `SlotInput::period` を要する。
let params = DecodeParams::for_band((200.0, 3_000.0))
    .depth(Depth::Deep)
    .rx_freq(1_000.0)
    .tol(10.0)
    .station("K1ABC", "FN42")
    .qso("JA1XYZ", "PM95", mfsk_core::decoder::QsoProgress::Report)
    .averaging(true);
let mut decoder = Decoder::<Q65a30>::new(params);
decoder.extras_mut().max_drift = 0;
assert!(decoder.params().averaging);
# }
```

**`dt_sec`、`SearchParams`、`SyncCandidate`。** WSPR・JT9・JT65・Q65 では、
結果の `dt_sec` は**公称開始位置** — モードの `tx_start_offset_s`
（Q65-15/30 以外の 4 モードはどれも、WSJT-X が音声を始める 1.0 s） — から測り、符号付きなので、
早く始まったフレームは負になる（#397。以前は Q65 と JT65 でバッファ先頭から
測っており、0.5 s 早いフレームが −0.013 s と +0.442 s になっていた）。
`Q65Result` / `Jt65Result` / `Jt9Result` の `to_decoded` はこのフィールドを読む。
スキャン系のモードは
`engine::search` にある 1 つの粗探索の語彙を共有する（#394）:
`SearchParams { freq_min_hz, freq_max_hz, time_tolerance_early_sec,
time_tolerance_late_sec, score_threshold, max_candidates }`（窓は Q65 のそれが
非対称なので**秒**の early/late の組である。`SearchParams::symmetric(..)` は
両方を設定する）と `SyncCandidate { start_sample,
freq_hz, score }`。`freq_hz` は tone 0 で、`.dt_sec(nominal, rate)` が
変換する。`SearchParams::default()` は無い: 既定値はモード固有のデータなので、
各モードが `search::default_search_params()` を持つ
（Q65: 200-3000 Hz、±1.0 s、8 候補、threshold 0.1）— `SearchTuning` が上書きするのはこれである。
JT9 はここから帯域だけを取る。JT9 のスキャンは `jt9` の `sync9` 段で、独自の時間窓やスコア閾値を持たない（#726）。
FT8・FT4・FST4 は、
`start_sample` の代わりに `dt_sec` を持つ `engine::sync::SyncCandidate` を
意図的にそのまま使う。

**uvpacket** は `Decoder` の外に独自の送信器と受信器（`uvpacket::tx`、`uvpacket::rx`）を
持つ: FEC の母符号だけを再利用する、WSJT 由来ではない応用例である。詳細は
[`UVPACKET.md`](UVPACKET.ja.md) にある。

**MSK144** も設計上 `Decoder` の外にある: FSK ではなく、`msk144::decode::decode_slot` は
`engine::pipeline` を迂回する。T/R 周期全体を走査してピングを探す。`msk144::decode::Stream` は
同じ走査を WSJT-X のリアルタイム `mskrtd` と同じ形で行う（#497）。音声を任意の長さに区切って `push` すると、
0.6 秒の窓が揃い次第その窓のデコードが返り、`t_s`（`f64`）は最初のサンプルから数える。雑音レベルはセッションを
通じて持ち越し、`new_period()` は `mskrtd.f90:88` が新しい周期でするように重複チェックだけをリセットし、
`reset()` はすべてを忘れる。1 スロットをどんな区切り方で与えても `decode_slot` と同じ結果になる
（`tests/msk144_stream.rs`）。送信は `msk144::tx` の `message_tones`（`genmsk_128_90.f90`）と
`synthesize` で、WSJT-X の変調器と同じく、フレームを周期から 0.5 秒引いた長さだけ 1500 ± 500 Hz で繰り返す。

**JTTY**（WSJT-X 3.2.0-rc1 の微弱信号キーボードチャット用モード。`lib/jtty/` の
移植で、#477 と `docs/notes/JTTY_UPSTREAM.md` で管理）は、ここで唯一 **スロットを持たない**
モードです。31.25 ボーの 4-GFSK、1.888 秒のフレーム（59 シンボル: 同期 13 + データ 46）が
いつでも始まり、メッセージは複数フレームからなり、受信側が組み立てます。C・Kotlin・Swift からは
受信器のハンドルで、`mfsk_jtty_*`・`MfskJttyReceiver`・`JttyReceiver` が
[`BINDINGS.md` §2.8.1](BINDINGS.ja.md#281-jtty--スロット呼び出しではなく受信器ハンドル) にあります。そのため MSK144 と同様 `Protocol` と
`PROTOCOLS` の外にあり、受信器は *逐次入力* です。`jtty::rx::Stream` は任意サイズの
チャンクで音声を受け取り、メッセージ更新を `push` の内部で呼び出し元スレッド上の
コールバックへ渡します（`parallel` 有効時は rayon のプールも使います。結果はスレッド数に
依存しません）。背後の `Receiver` は不変テーブルだけを持ち `Arc` で共有できるので、
音声チャンネルごとに `Stream` を作ってもバッファ 1 つ分のコストです。

```rust
# #[cfg(all(feature = "jtty", feature = "fft-rustfft"))] {
use std::sync::Arc;
use mfsk_core::jtty::rx::{Params, Receiver, Stream};
use mfsk_core::jtty::source::{Atom, CallAction};
use mfsk_core::jtty::tx;

// 1 フレーム "CQ K1ABC"。送信の最後のフレームには end-of-message が立つ
let atoms = [Atom::call(CallAction::Cq, "K1ABC")];
let tones = tx::tones(&atoms).expect("encodable");
let mut audio: Vec<i16> = vec![0; 12_000];                 // 頭に 1 秒の無音
audio.extend(tx::synth_f32(&tones, 1500.0, 3000.0).iter().map(|&x| x as i16));
audio.extend(std::iter::repeat(0).take(4 * 12_000));       // 終わるまでの余白

let mut stream = Stream::new(Arc::new(Receiver::new()), Params::default());
let mut updates = Vec::new();
for chunk in audio.chunks(4096) {                          // チャンクサイズは任意
    stream.push(chunk, &mut |u| updates.push(u));
}
stream.finish(&mut |u| updates.push(u));                   // 未完のものを吐き出す
assert!(updates.iter().any(|u| u.text.contains("CQ K1ABC")));
# }
```

更新には `calls` もある。メッセージのコール要素（call atom）が運ぶコールサインで、届いた順に
1 回ずつ（上の例では `["K1ABC"]`）。テキストを解析せずに局の一覧や地図に載せるためのもの（#650）。
自由文として打たれたコールサインはコール要素ではないので入らない。upstream の更新にこの項目は無い。

**送信**はテキストから始まる。`jtty::pack::pack(text, profile)` は upstream の
`pack_jtty` で、テキストを正規化し（大文字化、`~` と NUL は空白、空白は 1 個に畳む、
64 文字のアルファベット外は `#`）、動的計画法で**フレーム数が最小**になるよう選ぶ —
アクション付きのコールサイン（`CQ K1ABC CQ`）、制御フレーズ（`TU`）、数値、グリッド、
`599 <地名>`、Field Day の `3A EMA` は 1 フレーム、それ以外は 5 文字で 1 フレーム。
`ExchangeProfile::RttyRoundup` はシリアル番号と州の候補を加える（`599 5` は `599 005`
として送られる）。他のプロファイルは同じ結果になる。切り詰めずに拒否する: 80 文字超、
16 フレーム超、収まらないシリアルは `PackError`。結果は `jtty::tx::tones` と
`synth_f32` が取る形。upstream 自身の `pack_jtty` と 3 525 メッセージ × 交換プロファイルで
突き合わせている（`tests/jtty_pack.rs`）。毎回同じフレームになる。WSJT-X の GUI がその外側に持つもの — F キーテンプレート、
N1MM タグ、運用状況からのプロファイル判定 — はホスト側の方針でライブラリには無い
（QSO 状態に依存するデコーダについて #463 が同じ線を引いている）。

```rust
# #[cfg(feature = "jtty")] {
use mfsk_core::jtty::pack::{self, ExchangeProfile};

let tones = pack::tones("cq k1abc cq", ExchangeProfile::Unknown)
    .expect("packs")
    .expect("not empty");
assert_eq!(tones.len(), 59);                       // 1 フレーム
assert_eq!(pack::pack("HELLO WORLD", ExchangeProfile::Unknown).unwrap().len(), 3);
# }
```

`Params` は `rjtty` が取るものを持ちます。運用者の受信周波数と許容幅（チャンネル 0）、
同期の下限 `smin_db`、チャンネル 1〜`nchan` が監視する帯域（運用周波数外の局を、
WSJT-X v3.3.0-beta11 以降は 200〜2800 Hz を 9 つに分けたタイル（各タイルより 10 Hz 広い）で探します。
rc1 と beta6 は 1350 ± 150 Hz と 1650 ± 150 Hz の 2 つでした）。`.subtract`（既定 on）はデコードした
フレームを信号から引き、それ以前のウィンドウを探し直します。強い局の下の弱い局が
取れるのはこのためで、off にすると単一信号の受信器になります。`Receiver::scan` /
`scan_messages` は録音全体を一度に処理する形で、同じサンプルを逐次に流した結果と
完全に一致します。`MessageUpdate` はメッセージが伸びるたびに 1 回、完了（`complete`）
または打ち切りで最後に 1 回出ます。`id` はメッセージの存続中変わりません。基準機での
実測は 0.47 秒ウィンドウあたり 1 スレッドで 11.7 ms（実時間の 43 倍）。既知の限界
（upstream の受信器と共通、#488）: 約 12〜16 Hz/s を超える周波数ドリフトは追従せず、
低軌道衛星の最接近付近ではこれを超えうる。

**SNR の比較可能性。** `Jt65Result::snr_db` と Q65 のそれは WSJT-X の
2500 Hz 基準帯域に換算されている。`Jt9Result::snr_db` は**されていない** —
JT9 の多段 AGC/IFFT/コヒーレント加算パイプラインは単純な帯域幅オフセットに
還元できないため、相対値専用である（JT9 のデコード同士で比べること。
他プロトコルの `snr_db` と比べないこと）。WSPR のそれは `wsprd` 較正の
候補 SNR で、`wsprd` 自身がスポットの隣に表示するのと同じ数値である。

### 2.6 メッセージの受理

この層より下は全て誤り*検出*である — LDPC のパリティ検査、そして CRC。
どちらも、出てきたものが誰かが実際に送ったメッセージかどうかについては
何も言わない。CRC-14 の偽陽性とは、デコーダが収束した符号語が送信された
ものではなかった場合であり、その 77 情報ビットは実質的に一様で、その半分
以上が構文的に妥当なメッセージに展開される。

`MessageCodec::is_plausible` がそれを拒否する。**本家に対応物は無い** —
`ft8b.f90` は `nbadcrc` と `nharderrors <= 36` だけで受理しており、本
クレートの上限もその同じ 36 である。つまりこれは移植ではなく判断であり、
判断はバンドを知っている側のものである。

**どこで効くか** (一様乱数 200 万個の 77 ビット。
`wsjt77::tests::phantom_survival_is_bounded` が上限を固定。2026-11-26 測定):
free text、DXpedition、Field Day、telemetry、標準、EU VHF /P、RTTY Roundup は
`unpack77` が受理するものをすべて通し、WSPR 型は 98.5 % を通す。つまり
文法の実質は 3 つの腕である。**非標準コール (`i3=4`) は 5.3 %** が通り、
二つのコールが未解決ハッシュの EU VHF contest (`i3=5`) は**すべて**拒否する。
`unpack77` が受理するもののうち 63.5 % が通る。WSJT-X は全部通す。実際の
混雑バンドの録音 65 件 (2 つのコーパスの `jt9` 形式の参照復号 936 件と 402 件)
を 5 つのデコーダ構成に通し、検査の有無で比べると、今も拒否するのは
**偽の復号 1 件** (`CQ ZNEWVJUSXYW`) だけである。`i3=4` の番号部が最大 3 桁の
数字の連続を取るようにする前は、`jt9` が復号する特殊イベント局 `DM100ZM` と
`LZ365BM` (参照復号 28 件のうち 25 件) も拒否していた。コールサインの文法は、JTDX の
`ALLCALL7.TXT` (PSK Reporter で観測された 100 303 件) の 99.991 % を受理する。標準コールで運べない
225 件 (メッセージでは `i3=4` で送られる) のうち 8 件は検査が拒否する (4 件は綴り違いに見え、
3 件はプレフィックスが 4 文字の特殊イベント局に見える: `8J4Y70A`、`8J9J2BM`、`DL0E35Y`。
雑音スロットでの測定を待って緩める段階)。EU VHF contest と WSPR 型の腕は、それらを含まない
録音では本物を拒否しなかったが、この証拠では検証できていない。そのまま残している。
本家と同じ受理 (偽の復号も含む) が欲しい呼び出し側は
`.message_filter(|_| true)` を指定する。

**判定はテキストではなくフィールドに対して行う。** `unpack` は
`Wsjt77Fields`（復号済みフィールドとしてのメッセージ）を返し、判定は
*コールサイン欄*を見る。レンダリング済み文字列に問いを立てると、トークンに
割り直して「どれがコールサインだったか」を推測することになる。
`JA1ABC 3Y0Z 6A EMA` をその方式で判定すると `6A` と `EMA` をコールサイン
文法に掛け、`JA1ABC PM95 20` なら `PM95` と `20` を掛ける。issue #383 まで
実際にそうなっており、ARRL RTTY Roundup・free text・telemetry を丸ごと
拒否し続けていた。テキスト規則が検査しそうな他のもの（ARRL セクション番号、
グリッドの境界、RTTY 交換の範囲）は、既に復号時に強制済みである。

コールサインを持たない型が2つあり、名指しで扱う。free text と telemetry は
冗長性が皆無（ほぼ全ビット列が妥当な値）なので受理し、EU VHF contest は
ハッシュ2つしか持たないので、どちらかが解決したときだけ受理する。

extra は 1 つ、`Ft8Extras`・`Ft4Extras`・`Fst4Extras` の `filter: MessageFilter` — つまり
**フレーム系の全モード** — で、値は 4 つある:

| 値 | 判定 |
|---|---|
| `MessageFilter::Default` | プロトコルが既定で codec の判定を走らせるなら（FT8 と FT4。FST4 は走らせない）それ、走らせないなら判定なし |
| `MessageFilter::Codec` | codec の判定のみ — 既定でオフのプロトコルで有効化する一行の手段 |
| `MessageFilter::AlsoAccept(f)` | codec の判定 **＋** `f` が受理するもの。判定を広げるだけで、減らすことはない |
| `MessageFilter::Only(f)` | 判定を `f` で丸ごと置き換える |

`f` は `fn(&Wsjt77Fields) -> bool` — 関数ポインタなので、extras は `Clone` かつ `'static`
のままである（何もキャプチャしないクロージャはこれに型強制される）。

```rust
use mfsk_core::decoder::{DecodeParams, Decoder, MessageFilter, SlotInput};
use mfsk_core::ft8::Ft8;
use mfsk_core::msg::wsjt77::Wsjt77Fields;

/// 配備先が知っていて、コールサインの文法が知らないもの。メッセージは
/// フィールドとして見え、`callsigns()` は厳密にコールサイン欄だけで
/// あり、grid や report が紛れ込むことはない。
fn special_event_only(m: &Wsjt77Fields) -> bool {
    m.callsigns().all(|c| c.starts_with("8J"))
}

let audio = vec![0i16; 180_000]; // 15 s @ 12 kHz
let params = DecodeParams::for_band((200.0, 3_000.0));

// codec の判定 ＋ それが知らないコールサイン。
let mut widened = Decoder::<Ft8>::new(params.clone());
widened.extras_mut().filter = MessageFilter::AlsoAccept(special_event_only);

// 一切の判断をしない — CRC を通ったメッセージは全部、ファントム込みで。
// これが本家の受理規則そのものである。
let mut unfiltered = Decoder::<Ft8>::new(params);
unfiltered.extras_mut().filter = MessageFilter::Only(|_| true);

// 無音には実信号も CRC 生存者も無いので、フィルタ無しの方も空で返る。
assert!(widened.decode(&SlotInput::i16(&audio)).rows.is_empty());
assert!(unfiltered.decode(&SlotInput::i16(&audio)).rows.is_empty());
```

`MessageFilter::Only(f)` が置き換える側の判定は、そこに到達した CRC 生存者のおよそ 2/3 を
落としているので、緩い `f` はファントム行を表に出す。

**FT8 は、ポリシーに関わらず `/R` と `TU; ` のメッセージも落とす。** #439 以降、
FT8 は `ft8b.f90`（WSJT-X 3.0 以降）が CRC の直後にすることと同じことをする:
コンテスト中でなければ、`/R` を含む、または `TU; ` で始まる標準または RTTY
Roundup のメッセージは捨てられ、そのパスは次へ進む。これはポリシーより前に
あるので、`MessageFilter::Only(|_| true)` でもそれらの行は戻らない。戻すのは
ブロックの `contest` が `Contest::None` 以外であることで、`CALL1/R CALL2` や `TU; CALL1 CALL2` が実トラフィック
になるコンテストではこれが正しい設定である。

**既定でオンなのは FT8 と FT4。理由は減算である。** 受理したものを減算する
経路では、誤ったデコードは表示上の問題では済まない。`SicRounds` と
`SicEarly` は、次に探す前に復号した波形を音声から取り除く。
`qso3_busy.wav` での実測では、判定を切ると `SicEarly` がファントム
`CQ G47OXF RD84` を受理して減算し、その下にいた実信号 `CQ EA2BFM IN83` を
失う — 18/18 が 17/18 になる。単一パス経路では、同じ判定が `max_cand = 200`
で 2 行のゴミを落とし、**実機が使う深さでは 1 件も落とさない**。

FT4 も同じ CRC-14 と同じ SIC 経路を持つので、自前の実測が揃った時点で
同じ扱いになった — `ft4sim` コーパスの閾値帯（−21..−13 dB、ITU-R 4チャネル）
720 スロットで、ファントム行 **7 → 2**、golden 行 **353 → 354**、
50% 交差 SNR は4チャネルとも **0.00 dB 変化なし**。動いた唯一の recall セルは
*増える*向きで、拒否されても候補ラダーが止まらないため。このコーパスが
試せないのは、この判定が珍しいコールサインに負わせるリスク（全スロットが同一コールサイン）。
判定が ITU の表で接頭辞まで見ていた間は、そのリスクは実在した: PSK Reporter で FT4/FT8 に
スポットされた 100 303 局のうち 13 局（特別局）を拒否し、表は `cty.dat` の英字＋数字の
接頭辞 138 個のうち 57 個を欠いていた。表を切っても測れた限りの何も変わらなかった
（FT8・FT4 の tier C、ビジーバンドのコーパス、golden、FT4 の雑音 3 000 スロット）ので、
#612 で外した。残るのはコールサインの文法で、広げたい運用は引き続き
`MessageFilter::AlsoAccept` を使う。

**FST4 はオフのまま。** 測っていないからではない: CRC-24 により偽陽性率が
他の2つより 512 倍低く、判定が落とすものがほとんど無い一方、recall を失う
可能性だけは同じだからである。

**未使用時のコストはゼロ。** ポリシーは行コールバックや予算のような `&dyn Fn` ではなく、
エンジンの型パラメータである。`MessageFilter` の各バリアントがそれぞれ自前の monomorphize
されたコピーを選び、`Default` はゼロサイズ型 `DefaultPolicy` を持ち、既定でフィルタしない
プロトコルでは**メッセージの復号すら行われない** — どちらの条件もそのコピーの中ではコンパイル時
定数である。行コールバックは*デコード*ごとに1回発火するが、こちらはメッセージ段に到達した
候補ごとに発火する。型パラメータにする価値があるのはそのため。

---

### 2.7 広帯域 IQ 入力

`mfsk_core::iq` は、これまでのデコーダが 12 kHz の実数音声を受け取るところへ、広帯域の複素 IQ
ストリーム（SDR、IQ 録音）を受け取ります。ライブラリの範囲は DSP とデコードまでで、デバイス制御、
UI、スポット送信は含みません。**信号を探すことはしません**。どのダイヤル周波数がどのモードかは
呼び出し側が指定し、チャンネル内の音声は、デコーダが自分の `DecodeParams` の帯域で探索します。

**1 チャンネル: `IqToAudio`**。12 kHz 以上の任意の整数レートの IQ から、そのダイヤル周波数について
送受信機の USB 出力が運んだはずの音声を作ります。

```rust
use mfsk_core::iq::{IqError, IqSampleFormat, IqStream, IqToAudio};

let stream = IqStream::new(768_000, 14_200_000.0, IqSampleFormat::Cf32);
// 14.290 MHz は中心から 90 kHz 上: 帯域内で、DC から離れている。
let mut ch = IqToAudio::new(stream, 14_290_000.0).unwrap();
let mut audio = Vec::new();
ch.push_cf32(&[0.0; 2 * 1024], &mut audio);   // I/Q インターリーブ。12 kHz の f32 音声を追記する
assert_eq!(ch.samples_in(), 1024);
// チャンネルの 0〜6 kHz の窓の中に DC があれば拒否される。
assert_eq!(IqToAudio::new(stream, 14_199_000.0).err(), Some(IqError::TooCloseToDc));
```

配置は最初に検査されます。チャンネルの音声 0〜6 kHz の窓が `±Fs/2` の内側にあること
（`IqError::OutsideBand`）、ストリームの DC を含まないこと（`TooCloseToDc`）、レートが小さな有理比で
12 kHz に届くこと（例えば 999 983 Hz は `UnsupportedRate`、12 kHz 未満は `RateTooLow`）です。
経路は次のとおりです。チャンネルの音声 3 kHz を DC に混合し、短い FIR デシメータのカスケードで
24〜48 kS/s まで下げ、ポリフェーズの `L/M` リサンプラで正確に 12 kHz の複素信号にし、そこで鋭い
ローパスを 1 段かけ、元の位置へシフトし戻して、実部を取ります。

**使える音声はおよそ 200 Hz から。** 実部を取ると、ダイヤルより*下*の側波帯が必要な側波帯に折り返します。
そのためローパスは、ナイキストではなく音声 0 Hz のところで鋭くなければなりません。通過は音声
200〜5800 Hz、阻止は −200 Hz です。0〜200 Hz の信号は減衰し、確実には復号できません。SSB 受信機自身の
フィルタもこの辺りから始まります。複素入力をデコーダへ直接渡す方式ならこの制約は無くなりますが、
このフロントエンドよりはるかに大きな変更になります（issue #534）。

**cells フロー用の 8 kHz。** `IqToAudio::with_audio_rate(stream, dial_hz, AudioRate::Hz8000)` は、8 kHz で動く
FT8 / FT4 の cells フローのために、12 kHz にしてから 2 段目のローパスで 8 kHz に落とすのではなく、IQ から直接 8 kHz の
音声を出します。窓は 12 kHz のものを縮めたもの（中心 2 kHz、音声 200〜3800 Hz を通し、-200 Hz で止める）で、120 dB も
音声インデックス 0 が IQ サンプル 0 であることも同じです。`IqToAudio::new` は `AudioRate::Hz12000` で、出力は変わりません。
Pi Zero 2 W（1 コア、184 375 S/s の 7041 kHz の IQ 6 分）では、前段は 1 コアの 3.8 % で、12 kHz にしてからポリフェーズで
8 kHz にする場合は 5.6 % でした（`IqReceiver` 経由では 3.9 % と 5.7 %）。cells フローは `jt9` の 1 176 件中 1 099 件をデコードし、後者は 1 102 件でした（録音 2 本）。

**N チャンネル、UTC 基準: `IqReceiver`**（FFT バックエンドが必要）。チャネライズとスロット切り出し
だけを行い、**何もデコードしない**。どのダイヤル周波数がどのモードかは呼び出し側が指定し、
ストリームの UTC を伝え、完了したスロットを所有権付きの `CompletedSlot` として引き出す。
デコードは呼び出し側の仕事で、チャンネルごとに 1 つの `AnyDecoder` を使う — チャンネルごとに
独自のオプションと独自のコールサイン表を持ち、デコードは任意のスレッドで走らせられる
（スロットは所有権付きで `Send`）。

```rust
# #[cfg(all(feature = "ft8", feature = "ft4", feature = "fft-rustfft"))] {
use std::collections::HashMap;
use mfsk_core::Mode;
use mfsk_core::decoder::AnyDecoder;
use mfsk_core::iq::{IqReceiver, IqSampleFormat, IqStream};

let mut rx = IqReceiver::new(IqStream::new(768_000, 14_200_000.0, IqSampleFormat::Cf32));
let ft8_decoder = AnyDecoder::with_defaults(Mode::Ft8); // チャンネルごと: 独自のオプションとハッシュ表
let ft4_decoder = AnyDecoder::with_defaults(Mode::Ft4);
// チャンネルはモード（と先頭部分のポイント）をデコーダから受け取るので、モードは 1 回しか書かない。
// 窓に DC が入る、または帯域外なら Err。`Mode::Ft8` だけを渡してもよい: スロット全体のみ。
let ft8 = rx.add_channel(14_074_000.0, &ft8_decoder).unwrap();
let ft4 = rx.add_channel(14_080_000.0, &ft4_decoder).unwrap();
// チャンネルが多いときは 1 つのポリフェーズフィルタバンクを共有する（下の「2 つのチャネライザ」）:
//   IqReceiver::with_channelizer(stream, Channelizer::Pfb)?
let mut decoders = HashMap::from([(ft8, ft8_decoder), (ft4, ft4_decoder)]);

// rx.set_time(utc_ns, at_sample);   // 時刻の読みが得られるたびに
let mut slots = Vec::new();
rx.push_cf32(&vec![0.0f32; 2 * 4096], &mut slots); // I/Q インターリーブ。push_cs16 / push_bytes もある
for slot in slots {
    // `decode_slot` がこの配信に `decode` か `decode_prefix` かを選ぶ。デコーダのモードと
    // 違うモードで切ったスロットなら `Err(ModeMismatch)`。
    let out = decoders.get_mut(&slot.channel).unwrap().decode_slot(&slot).unwrap();
    for row in &out.rows {
        println!("{:.1} Hz  {}", slot.abs_freq_hz(row.decoded.freq_hz), row.decoded.text);
    }
}
let report = rx.retune(14_201_000.0); // RetuneReport { paused, resumed }
assert!(report.paused.is_empty());
rx.gap(1_000); // サンプルの欠落
# }
```

`Mode` は `registry::Mode`（0.12 の `iq::IqMode` を置き換える）で、そのビルドが持つ範囲の
FT8、FT4、FST4 の 5 周期、WSPR、JT9、JT65、Q65 の 10 サブモードである。`CompletedSlot` は
`channel`、`mode`、`dial_hz`、`period`（グリッド上のスロット番号）、`start_sample`、
`utc_ns`（時計があるとき）、`audio: Vec<f32>` を持つ — スロットの名目開始位置からの 12 kHz
音声なので、`dt` は WAV のときと同じ読みになる。`slot.input()` は `SlotInput`（音声と
`period` で、平均と a7 が連続するスロットを見られる）、`slot.abs_freq_hz(audio_hz)` は
ダイヤル + 音声周波数である。公開の IQ 型は `#[non_exhaustive]` である。
チャンネルはデコーダから作り（`add_channel(dial, &decoder)`、下記）、`decoder.decode_slot(&slot)` で
デコードする: 別のモードで切ったスロットは `Err(ModeMismatch)` になる。確かめないのは従来の
`decoder.decode(&slot.input())` だけで、これにはチャンネルを追加したときのモード（`slot.mode`）の
デコーダを渡す。違うと、スロットは別のモードの音声としてエラーなしにデコードされる。

*時間*: サンプル数が時計で、与えない限り時刻源は読まない。チャンネルの音声インデックス `k` は
サンプル 0 から `k/12000` 秒後で、周期 `T` のモードのスロット `j` は UTC の `[j·T, (j+1)·T)`
を覆う（整数で計算）。`set_time(utc_ns, at_sample)` は時計の観測値（Unix エポックからの
ナノ秒。`at_sample` は入力サンプル数で、`samples_in()` と同じ数え方）を受け取り、
`slotgrid::SampleClock` を通じて上限付きの速度で追従するので、水晶やホストの時計がドリフト
してもスロット境界はミリ秒単位で動くだけで、スロットは失われない。観測が引き起こした
`ClockChange` を返す: `First`（時計が設定された）、`Slewed { by_ns }`（範囲内。前回の観測
からの時間の最大 400 ppm、FT8 のスロット 1 つで 6 ms 動く）、`Stepped { by_ns }`（1 秒より
離れている: ドリフトではなく時計が設定し直されたもの。開いているスロットはその跳びを
またぐので捨てられる）。観測が無ければグリッドはサンプル 0 から自走し、録音の再生に向く。
スロットは常に自身の境界から始まる: ストリームが時計よりわずかに速いときは、最初の数サンプルが
前のスロットの最後のサンプルになる。スロットは全部届いてから完了し、ストリームが途中から
始まったときの部分スロットは完了しない。スロットの最後の音声サンプルは、それを運ぶ最後の IQ
サンプルの数フィルタ長後に出てくるので、録音には、ライブのストリームと同じように、終端の後に
少し余白が要る。

*クロックが公称値と違う音源（#686）*: チェーンは1つの整数レートに対して作られているので、実際には数%多く、
または少なく届ける音源（`rtl_tcp` サーバ、安価な USB 機器、中途半端なクロックのサウンドカード）は、その分
時間軸が歪む。1.4〜2.9% では FT8 の 79 シンボルが 180〜370 ms ずれ、混合周波数も、チャンネルの
中心からの距離の `eps` 倍だけずれる。ストリームには、チェーンが受け付ける最も近いレートを与え、
残りを伝える: `let (nominal, ppm) = iq::plannable_rate(real_hz)?;`（実レートの ±500 ppm 以内。
`IqStream::new(nominal, ..)`）、続いて `rx.set_rate_offset_ppm(ppm)`。すると全チャンネルの音声は、真の
12 kHz の格子に乗る（12 kHz ベースバンドの分数遅延段。群遅延なし。NCO と PFB のサブバンドも実レートに
従う）。`set_time` / `utc_of` は、サンプル数を実レートで読む。実行中に変えられ、位置は連続に動き、
スロットは失われない。上限は `IqReceiver::MAX_RATE_OFFSET_PPM`（50000、5%）。オフセットを設定しなければ、
計算は従来のまま。`rx.track_rate(Some(RateTrackConfig::default()))` は、代わりに `set_time` の読みから
オフセットを学習する: アンカー（`utc - samples / Fs`）は、足りないオフセットの分だけ毎秒下がり、数分の
読みの最小二乗の直線（傾きが誤差の 3 倍を超えたとき）がオフセットをその分動かす。1 回の補正は
400 ppm まで、早くても 1 分に 1 回で、時計が段差で動くと窓は空になる。読みから、ネットワーク遅延と
そのジッタを取り除くのは呼び出し側。この段のコストは、768 kS/s で 1 チャンネルあたりコア 0.016%
（なしで 0.59%）。チェーンのフィルタは公称レートのままで、数千 ppm までは問題ない。スロットの
`start_sample` は、公称レートでのサンプル位置。

*IQ での早期デコード*: デコーダから作ったチャンネル（`rx.add_channel(dial, &decoder)`。
`Decoder<P>` でも `AnyDecoder` でも `ChannelSpec::from(&decoder)`）は、`decode_prefix`（§2.3）のために
先頭部分でも渡される。`push_*` は、デコーダの `prefix_points()` の各ポイントでちょうど切った先頭部分、続いて
スロット全体を、この順で同じ `Vec<CompletedSlot>` に渡す（区別は `slot.is_whole()`）。
**`decoder.decode_slot(&slot)` が各配信をデコードする**: 先頭部分、またはこのデコーダが先頭部分を
デコードした周期の全体は `decode_prefix`、それ以外の全体は `decode` を通り、デコーダと違うモードで切った
スロットは `Err(ModeMismatch)` でデコードされない。`decode_slot_with(&slot, budget, on_row)` は期限とストリーム行を足す。
`prefix_points()` はモードではなくデコーダの設定に従う: FT8 の `SicEarly` なら `[141_696, 162_432]`、
それ以外はすべて空。オプションを変えたら、デコーダがそれを持ったあとで `rx.update_channel(id, &decoder)` を呼ぶ:
ポイントは次に開くスロットから効き、チャンネルのモードと違うモードの spec は `Err(IqError::ModeChange)`。
`Mode` だけならスロット全体のみのチャンネルで、`set_prefix_points(id, points)` は 0.15 から deprecated（従来どおり動く。`update_channel` はモードを名指しし、失敗の理由を返す）。
古い spec（チャンネルにはポイントがあり、デコーダは求めない）でも、`qso3_busy.wav` では行は 14 と 14 で同じ、
SNR の差は 0.1 dB 以内だった（`IQ_PREFIX_DESIGN.md` §10）。
スロットのレベルは最初の先頭部分で測り、そのスロットの残りにも使うので、デコーダは 1 周期を
1 つのレベルで見る。チャンネルが一部を渡し済みの周期は再び渡さない（時計が後ろへ跳んだ場合）
ので、2 つの録音を継ぎ合わせたデコードは起きない。ポイントは既定で無効で、設定しない
チャンネルは以前とまったく同じスロットを受け取る。設計: `docs/notes/IQ_PREFIX_DESIGN.md`。

*スロットの無いチャンネル*: `rx.add_audio_channel(dial_hz)` は `add_channel` と同じように
チャンネルを置くが、何も切らない。自前のスロットを持たない受信器、JTTY の `jtty::rx::Stream`
のために、連続した 12 kHz の音声を保つ（#650）。`rx.take_audio_from(id, &mut buf)` はその音声を
最初の途切れまで取り出し、先頭サンプルの音声インデックスを返す。`None` が返るまで呼ぶ。
再チューンやギャップは後ろのインデックスで、時計の付け直しは UTC が跳んだので同じインデックスで、
それぞれ新しい区切りを始める。次に期待するのと違うインデックスは、前後が 1 つの録音ではない
ことを意味する（受信器を finish して reset する）。`rx.utc_of_audio(k)` はインデックス `k` の
UTC。音声は `take_audio` と同じく正規化していない（`take_audio` は従来どおり区切りをつないで
返す）ので、`Stream::push` の前に `i16` へ換算する。
`rx.add_audio_channel_at(dial_hz, AudioRate::Hz8000)` は代わりに 8 kHz で保つ。インデックスは 8 kHz で数え、
`rx.utc_of_audio_at(k, AudioRate::Hz8000)` がその UTC、`rx.audio_rate(id)` がどちらかを返す。`Direct` 経路だけで使える
（フィルタバンクは 12 kHz を出す: `IqError::AudioRateOnBank`）。

`mfsk_core::slotgrid` はその算術だけを取り出したもので、整数のみ、`std`・確保・アトミック
なしなので、組込みボードや C ABI の音声ストリームにも収まる: `SlotGrid::new(period_ns, rate_hz)`
（`start_of`、`next_start`、`follow`）、`SampleClock`（`observe`、`utc_of`、
`with_max_slew_ppm`、`with_step_ns`）、`SlotCutter<T>`（グリッドのレートでサンプルを
与えると、時計のアンカーに追従しながら各スロットを自身の境界で返す）。+13 ppm で 1 日、観測
値に 3〜11 ms のジッタを乗せたシミュレーションでも、スロットは 1 つも失われない
（`slotgrid::tests`）。

*再チューンと欠落*: `retune(center_hz)` は新しい中心周波数に収まるチャンネルをすべて動かし、
収まらないものを**一時停止**して、`RetuneReport { paused, resumed }` を返す。一時停止した
チャンネルはダイヤルを保ち、呼び出し側はデコーダとその表を保ち、後の再チューンでチャンネルが
帯域内に戻れば再開する（`channel_state(id)`: `Active` または `Paused(IqError)`）。`retune` と
`gap(lost)` はどちらも開いているスロットをすべて捨てる — 中心の変更やサンプルの欠落を
またぐ音声はスロットではない — そしてサンプル時計は続く。

*スレッド*: スロットはそれを完了させた `push_*` 呼び出しから返され、呼び出し側の好きな場所で
デコードされる — 混んだ FT8 では数百ミリ秒かかるので、ブロックできない呼び出し側はワーカーに
渡す。各スロットはデコーダに渡す前に固定の RMS に揃えられる。デコーダはスケールに依存せず、
IQ 自身のレベルを引き継ぐ理由がないためで、無音または NaN のスロットは返されない。

*形式*: `Cf32` と `Cs16` は型付きでもバイト列でも、`Cs8`（HackRF）、`Cu8`（RTL-SDR、128 = ゼロ）、
`Cs24` は `push_bytes` のバイト列で受け取ります。呼び出しをまたいで分割されたサンプルは引き継がれます。

*選択度*: チャンネルの音声 −200〜6200 Hz の外なら、帯域内のどこでも 120 dB（`iq::REJECT_DB`）。
すべてのフィルタをこの値の Kaiser 設計にしており、768 kS/s の理想 16 bit ADC の 2500 Hz 帯域での
ノイズフロアに相当します。各デシメータの折り返し端を狙った点を含め、レートごとに約 1150 点の妨害波位置で
実測した最悪値は、`Direct` 経路で 192 kS/s が −124.0 dB、768 k が −121.0、2.4 M が −122.0、`Pfb` 経路で
5 レート（窓をサブバンド全体に渡って動かし、各約 1000 点）とも −124.3〜−124.4 dB です。
`tests/iq_front_end.rs` と `iq::pfb` のユニットテストがこれを検査します。

*2 つのチャネライザ*: `IqReceiver::new` は `Channelizer::Direct` を使います。チャンネルごとに
`IqToAudio` を 1 つ置き、それぞれが入力レートから混合・間引きするので、コストはチャンネル数に比例します。
`IqReceiver::with_channelizer(stream, Channelizer::Pfb)` は、代わりに 1 つのポリフェーズフィルタバンク
（`iq::PfbChannelizer`）を全チャンネルで共有します。2 倍オーバーサンプルで、サブバンドは約 24 kHz 間隔、
各チャンネルの後段は、窓に最も近いサブバンド上の `IqToAudio` です。どちらもデコーダには同じ選択度の同じ
音声を渡し、IQ のデコードテストはすべて両方を通って WAV 経路と同じ集合になります。実測（1 スレッド、
release、`Cf32` 入力、1 コア比 %）:

| チャンネル数 | 768 kS/s Direct | 768 kS/s Pfb | 2.4 MS/s Direct | 2.4 MS/s Pfb |
|---:|---:|---:|---:|---:|
| 1 | 0.92 | 2.66 | 2.38 | 9.08 |
| 4 | 3.68 | 3.34 | 9.51 | 9.78 |
| 8 | 7.40 | 4.32 | 19.13 | 10.77 |
| 32 | 29.89 | 10.22 | 76.51 | 16.64 |
| 128 | — | 34.94 | — | 41.15 |

損益分岐はどちらのレートでも約 4 チャンネルです。アマチュアバンドの数モードなら `Direct` で足り、帯域全体の
スキマーには `Pfb` が向きます。バンクには 40 kS/s 以上のレートが必要です（それ未満は `UnsupportedRate`）。
設計と、マスク付き FFT（ビン間で −71 dB 漏れた）ではなくポリフェーズバンクにした理由は
`docs/notes/IQ_CHANNELIZER.md` にあります。

*根拠*: `tests/iq_front_end.rs` と `tests/iq_receiver.rs` は、実録音を両側波帯の IQ として（下側波帯が
漏れれば余分な復号として現れる）48 k、192 k、250 k、768 k、2.4 MS/s、I/Q 反転、DC から外した配置で
置き、WAV 経路と同じ復号集合を要求します。FT8 16/16 と 14/14、FT4 11/11 で、余分な復号は無く、周波数は
2 Hz 以内、DT は 0.05 秒以内です。`tests/iq_receiver_modes.rs` は WSPR（9/9）、JT9（5/5）、JT65、
Q65-120D と -300A について同じことを確認します。C ABI は
[`mfsk_iq_*`](BINDINGS.ja.md#282-広帯域-iq--sdr-ストリーム用の受信器ハンドル) です。

### 2.8 非標準・複合・接尾辞付きコールサイン

77 ビットのメッセージが持てる完全な非標準コールサインは高々 1 つで、残りはハッシュで運ばれる。このクレートは、そうしたメッセージを WSJT-X v3.2.0-rc1 と
まったく同じにアンパックする。issue #568 で、WS（旧 WSJT-X Improved）が非標準・複合・接尾辞付きコールサインの QSO のために組み立てる 168 通りのメッセージを、
テーブルの 2 つの状態で確かめた（`tests/ws_77bit_extension.rs`）。このトラフィックについて、呼び出し側が知っておくべきこと:

- **`<...>` は「このデコーダがまだ学んでいないハッシュ」を意味し、エラーではない。** 第三者の局には、メッセージのハッシュ部分がこう見える。完全なコールを見る前
  （型 4 のメッセージや CQ の前）のデコーダにも、こう見える。行に推測が入ることはない。テキストがテーブルを必要としたとき `RowDetail::hash_resolved` が立つ。
  `Decoder` はモードごとに 1 つを、セッションの間ずっと使い続けること。ある周期で聞いたコールが、次の周期で解決される。
- **レポートに入るコールは基本コールのことがある。** `DG2YCB/QRP` との QSO のレポートと R レポートに、`DG2YCB` を送るプログラムがある。最初のメッセージと RR73/73 には
  完全なコールが入る。メッセージのどこにも、両者が同じ局だとは書かれていない。相手の照合は WSJT-X と同じく基本コールで行い、ログに書くコールは、完全な形で運んだメッセージから取ること。
- **型 4 にはレポートもグリッドもない。** 平文の非標準コールを含むメッセージは、`<相手> 自局`、`... RRR`、`... RR73`、`... 73` になる。
  WSJT-X は、2 つのコールが標準メッセージに収まるときレポートを送る。標準コール 2 つ（`W1XYZ/P DG2YCB -05` は型 2）、または接尾辞のない標準コールと、もう一方を 22 ビットハッシュにしたもの
  （`W9XYZ <PJ4/K1ABC> -11`、型 1）である。一方が平文の非標準コールのとき、またはハッシュと `/R`・`/P` 付きのコールを組み合わせるとき（`W1XYZ/P <DG2YCB/MM> -05`）は送れない。
  この 2 つの入れ物は型 4 しかなく、型 4 にはレポートがないので、rc1 はそのパックを拒否する。形式としては、両コールをハッシュにした型 1
  （`<W250USA> <DG123YCB> -05`。rc1 はパックもアンパックもできる）でレポートを運べる。両方のコールが既知になってからである。WS はこの形のメッセージを組み立てるが、WSJT-X は組み立てない。
- **ハッシュは、同じハッシュを持つ保存済みコールに解決される。** 12 ビットのハッシュ（型 4）の値は 4,096 通りなので、500 個の異なるコールを持つデコーダは、出会う未知の
  12 ビットハッシュの約 11% を、何かの保存済みコールに解決する。22 ビットのハッシュで保存が 1,000 個なら約 0.024%（テーブルの大きさからの算術で、測定ではない）。
  解決された `<CALL>` は証拠として扱い、交信をログに書くときは、完全なコールを待つこと。
- **`/P` と `/R` はハッシュされるコールの一部である。** コールは接尾辞付きでハッシュされ、学習される（WSJT-X と同じ）。`learn_callsign("W1XYZ/P")` とし、`"W1XYZ"` とはしない。
- **QSO の進行制御はこのクレートの対象外。** こうしたメッセージに対する WSJT-X 自身の扱い（たとえば第 3 語のないメッセージをレポート 0 と数える）は、アプリケーション側のロジックで、移植していない。

詳細、表、根拠: [`docs/notes/WS_77BIT_EXTENSION.md`](../notes/WS_77BIT_EXTENSION.md)。

## 3. プロトコル

### 3.1 プロトコル毎の汎用 vs 専用

最初に読むべき地図がこれ。各行が 1 プロトコルで、各セルはその層が
**汎用**（汎用コアからそのまま再利用） か **専用** (そのプロトコル
自身のモジュールにあるコード) かを示す。

| プロトコル | FEC コーデック | メッセージコーデック | Sync mode | デコード入口 |
|-----------|---------------|--------------------|-----------|-------------|
| **FT8**  | 汎用 `Ldpc174_91` | 汎用 `Wsjt77Message` (77 bit) | `Block` — 3×Costas-7 | `Decoder<Ft8>`、内部は FT8 専用 `ft8::decode_block` エンジン [^ft8] |
| **FT4**  | 汎用 `Ldpc174_91` | 汎用 `Wsjt77Message` (77 bit) | `Block` — 4×Costas-4 | `Decoder<Ft4>`、汎用 `engine::pipeline` の上 |
| **FST4** | 汎用 `Ldpc240_101` | 汎用 `Wsjt77Message` (77 bit) | `Block` — 5×Costas-8 | `Decoder<P>`、汎用 `engine::pipeline` の上 |
| **WSPR** | 専用 `ConvFano` (畳み込み r=½ K=32 + Fano) | 専用 `Wspr50Message` (50 bit) | 専用 `Interleaved` [^wspr] | `Decoder<Wspr>`、専用 `wspr::decode` の上 |
| **JT9**  | 専用 `ConvFano232` (畳み込み、206 bit 枠) | 汎用 `Jt72Codec` (72 bit) | `Block` (長さ 1 スロット) | `Decoder<Jt9>`、専用 `jt9` 入口の上 |
| **JT65** | 専用 `Rs63_12` (RS GF(2⁶)、消失対応) | 汎用 `Jt72Codec` (72 bit) | `Block` (長さ 1 スロット) | `Decoder<Jt65>`、専用 `jt65` 入口の上 |
| **Q65**  | 専用 `Q65Fec` + GF(64) 上の QRA コーデック [^q65] | 専用 `Q65Message` (77 bit) | `Block` | `Decoder<P>`、専用 `q65::rx` の上 |
| **uvpacket** | 汎用 `Ldpc240_101` (punctured) | 専用 `UvPacketRawMessage` (バイトパイプ) | `Block` — Costas-4 [^uv] | 専用 `uvpacket::rx` |
| **MSK144** | 汎用 `Ldpc128_90` + CRC-13 | 汎用 `msg::wsjt77` (77 bit) | **なし — `Protocol` を実装しない** [^msk] | 専用 `msk144::decode::decode_slot` |
| **JTTY** | 専用 tail-biting 畳み込み r=½ K=10 (`jtty::tbcc`、list-WAVA は `jtty::trellis`) + CRC-12 | 専用 32 bit `jtty::source` 文法 (`Atom`)、1 メッセージが複数フレーム | **なし — `Protocol` を実装しない** [^jtty]、全フレームの先頭に 13 トーンの sync | 専用 `jtty::rx::{Receiver, Stream}` |

この表が可視化するパターン:

- **FT8 / FT4 / FST4** は「安い」追加 — LDPC + 77 bit メッセージ +
  ブロック Costas 同期で、ほぼ全部が汎用。
- **WSPR** は *FEC 系統*・*メッセージ長*・*sync mode* の 3 つを独立に
  差し替える — これらの軸が本当に直交している証拠。
- **Q65** は第 3 の FEC 系統 (GF(64) 上の非二進 QRA)、1 マクロから
  10 sub-mode、そしてデコード戦略の一群（§3.4）を、いずれも同じ
  `Protocol` super-trait の内側で加える。
- **uvpacket** は非 WSJT の応用例で、FEC マザーコードだけを再利用し
  汎用 TX/RX パイプラインは迂回する。詳細は
  [`UVPACKET.md`](UVPACKET.ja.md)。
- **MSK144** は唯一、trait 面そのものから外れるプロトコルだが、それでも
  FEC 層とメッセージ層は再利用する。
- **JTTY** も外れ、DSP より上は何も共有しない: FEC・メッセージ文法・受信器は
  すべて独自（`jtty::*`）で、受信器が逐次入力なのはこのモードだけである —
  [§2.5](#25-extras-と-decoder-の外にあるプロトコル)。

> この表は `mfsk-core/tests/common_selftest.rs` のコード共有ラチェット、
> `README.md` の共有率パラグラフ、`lib.rs` 自身のドキュメントが揃って
> 辿り着く先の正本である。ここを変えるならそれらも変わる。

[^ft8]: FT8 は FT4/FST4 と同じ `Decoder<P>` で駆動されるが、
    内部では `engine::pipeline` ではなく手調整された専用エンジン
    `ft8::decode_block` (ホスト・組込み共用) を通る。
    [§6](#6-engine-プリミティブ) を参照。

[^wspr]: `SyncMode::Interleaved` — チャネルシンボルすべての LSB に
    固定 162 bit sync vector の 1 bit を載せる形式で、ブロック Costas
    ではない。このバリアントを使うのは WSPR のみ。

[^q65]: `Q65Fec::decode_soft` は**設計上 `None` を返す** — 実デコードは
    bit-LLR ではなく GF(64) の確率ベクトル上で QRA コーデック
    (`fec::qra` + `fec::qra15_65_64`) が行う。`NTONES = 65` かつ
    `BITS_PER_SYMBOL = 6` (tone 0 は同期専用) が `GRAY_MAP` 長の契約を
    `[2^BITS_PER_SYMBOL, NTONES]` に緩めた事例。
    fast-fading メトリックには 2 つの形がある: 広帯域エネルギーのスペクトログラム全体を取る
    `fec::qra::intrinsics_fast_fading` (`63 x (64 x 1 トーンあたりのビン数 + 2 x 128)` 個の float: サブモード A で
    80 KB、E で 322 KB。WSJT-X v3.3.0-beta13 の 128 ビンのガード以前は 48 / 290 KB) と、**1 シンボルの行ずつ**与える `fec::qra::FastFadingStream` (`push_row`、最後に
    `finish`)。後者はメトリック `63 x 64` (サブモードによらず 16 128 B) だけを保持し、平均エネルギーを事前に
    知る必要がない。確率は浮動小数点の丸めの範囲で同じ (全サブモード・両モデル・テーブル全域の拡がりでの
    許容誤差テスト)、`FastFadingState` はビット単位で同じ。SNR 推定 (`esnodb_fast_fading`) は、復号後にもう一度
    広帯域エネルギーを要する。ストリームの下には
    状態を持たない部品 `fec::qra::FadingRow` がある。独自の配置を取る復号器 (1 行から複数の拡がり、複数候補のメトリックの
    交互配置、退避先のストア) 向けで、`metric(row, out)` は雑音分散で割る前の行のロジット、`noise_var(mean_energy)` と
    `probabilities(metric, noise_var, out)`、`state(noise_var)` は平均が分かった後の仕上げ。`weights()` と `es_no_metric()` は、自前の最適化した
    ループを持つ復号器に窓を渡す。

[^uv]: uvpacket は汎用パイプラインを迂回するため、`ModulationParams`
    定数のいくつかは装飾的 — trait と不変条件テストを満たすためだけに
    存在する。

[^msk]: MSK144 (issue #25) は連続位相の二値 MSK を offset-QPSK として
    送信し、864 サンプルのフレームを固定スロット内の既知オフセットに
    置くのではなく T/R 期間全体で繰り返す — したがって
    `ModulationParams`/`FrameLayout` も `engine::pipeline` も合わず、
    `Protocol` を実装する ZST も存在しない。独自の
    `msk144::decode::decode_slot` ドライバが `msk144::spd`/`msk144::sync`
    でピングを走査する。それでも 77 bit `msg::wsjt77` コーデックと汎用
    LDPC BP/OSD エンジン (`fec::ldpc_128_90`) は再利用する。WSJT-X `samples/MSK144/*.wav` に対する
    ゴールデン WAV recall は 3/3 (`tests/msk144_wsjtx_samples.rs`)。

[^jtty]: JTTY (WSJT-X 3.2.0-rc1、#477) は 31.25 ボーの 4-GFSK (`NSPS`
    384、GFSK BT 2、変調指数 1 なのでトーン間隔 = ボーレート) で、
    いつでも始まりうる自己完結した 1.888 s のフレーム — 同期 13 + データ 46
    トーン — からなる。T/R スロットが無いので `ModulationParams` /
    `FrameLayout` が言うべきことは無く、`Protocol` を実装する ZST も存在しない。
    `PROTOCOLS` にも載らない（モード番号 `MFSK_MODE_JTTY` を与えるのは
    `mfsk-ffi` だけ）。`jtty::rx::Receiver` は窓を、`Stream` はライブの
    入力をデコードし、どちらも `jtty_mdecode`（信号減算、遡及再スイープ、
    メッセージ組み立てを含む）を移植したもので、`jtty::pack` /
    `jtty::tx` がテキストを送信する。upstream の `rjtty` に対する recall:
    AWGN/フェージングスイープの 18 セルすべてで同一。tier C の 50 % 交差は
    −16.20 dB (AWGN) と −15.25 dB (中程度のフェージング)、360 ファイルで
    想定外のデコードは 0 件 (`tests/jtty_sweep.rs`)。


### 3.2 諸元

配線済み ZST は 30 個 — WSJT 系のプロトコルとサブモードが 26、
`uvpacket` のサブモードが 4。MSK144 と JTTY は参考として最終行に挙げてあるが
この 30 には**含まれない** — どちらも `Protocol` を実装しないため、レジストリ
にも `tests/protocol_invariants.rs` にも現れない。

| プロトコル       | スロット   | トーン | シンボル | トーン Δf  | FEC                   | Msg   | Sync          | 備考 |
|------------------|------------|--------|----------|------------|-----------------------|-------|---------------|------|
| FT8              | 15 s       | 8      | 79       | 6.25 Hz    | LDPC(174, 91)         | 77 b  | 3×Costas-7    | |
| FT4              | 7.5 s      | 4      | 103      | 20.833 Hz  | LDPC(174, 91)         | 77 b  | 4×Costas-4    | |
| FST4-15          | 15 s       | 4      | 160      | 16.667 Hz  | LDPC(240, 101)        | 77 b  | 5×Costas-8    | 最速 FST4、閾値約-20.7dB |
| FST4-30          | 30 s       | 4      | 160      | 7.143 Hz   | LDPC(240, 101)        | 77 b  | 5×Costas-8    | 閾値約-24.2dB |
| FST4-60A         | 60 s       | 4      | 160      | 3.0864 Hz  | LDPC(240, 101)        | 77 b  | 5×Costas-8    | 地上波主力サブモード、閾値約-28.1dB |
| FST4-120         | 120 s      | 4      | 160      | 1.4634 Hz  | LDPC(240, 101)        | 77 b  | 5×Costas-8    | 閾値約-31.3dB |
| FST4-300         | 300 s      | 4      | 160      | 0.5580 Hz  | LDPC(240, 101)        | 77 b  | 5×Costas-8    | 閾値約-35.3dB |
| FST4-900         | 900 s      | 4      | 160      | 0.1803 Hz  | LDPC(240, 101)        | 77 b  | 5×Costas-8    | スロット変換 10 782 720 点 |
| FST4-1800        | 1800 s     | 4      | 160      | 0.0893 Hz  | LDPC(240, 101)        | 77 b  | 5×Costas-8    | スロット変換 21 591 360 点、全モード中最大 |
| FST4W-120        | 120 s      | 4      | 160      | 1.4634 Hz  | LDPC(240, 74)         | 50 b  | 5×Costas-8    | FST4 の変調上の WSPR 型ビーコン |
| FST4W-300        | 300 s      | 4      | 160      | 0.5580 Hz  | LDPC(240, 74)         | 50 b  | 5×Costas-8    | (同上) |
| FST4W-900        | 900 s      | 4      | 160      | 0.1803 Hz  | LDPC(240, 74)         | 50 b  | 5×Costas-8    | (同上) |
| FST4W-1800       | 1800 s     | 4      | 160      | 0.0893 Hz  | LDPC(240, 74)         | 50 b  | 5×Costas-8    | (同上) |
| WSPR             | 120 s      | 4      | 162      | 1.465 Hz   | conv r=½ K=32 + Fano  | 50 b  | シンボル毎 LSB (npr3) | |
| JT9              | 60 s       | 9      | 85       | 1.736 Hz   | conv r=½ K=32 + Fano  | 72 b  | 16 分散位置   | |
| JT65             | 60 s       | 65     | 126      | 2.69 Hz    | RS(63, 12) GF(2⁶)     | 72 b  | 63 分散位置   | |
| Q65-15A          | 15 s       | 65     | 85       | 6.667 Hz   | QRA(15, 65) GF(2⁶) + CRC-12 | 77 b | 22 分散位置 | |
| Q65-30A          | 30 s       | 65     | 85       | 3.333 Hz   | (同 QRA codec) | 77 b | (同) | |
| Q65-60A          | 60 s       | 65     | 85       | 1.667 Hz   | (同 QRA codec)        | 77 b  | (同)          | 6 m EME |
| Q65-60B          | 60 s       | 65     | 85       | 3.333 Hz   | (同 QRA codec)        | 77 b  | (同)          | 70 cm / 23 cm EME |
| Q65-60C          | 60 s       | 65     | 85       | 6.667 Hz   | (同 QRA codec)        | 77 b  | (同)          | ~3 GHz EME |
| Q65-60D          | 60 s       | 65     | 85       | 13.33 Hz   | (同 QRA codec)        | 77 b  | (同)          | 5.7 / 10 GHz EME |
| Q65-60E          | 60 s       | 65     | 85       | 26.67 Hz   | (同 QRA codec)        | 77 b  | (同)          | 24 GHz+、強拡散 |
| Q65-120D         | 120 s      | 65     | 85       | 6.0 Hz     | (同 QRA codec)        | 77 b  | (同)          | 10GHz レインスキャッター/対流圏散乱 |
| Q65-120E         | 120 s      | 65     | 85       | 12.0 Hz    | (同 QRA codec)        | 77 b  | (同)          | 6m イオノスキャッター |
| Q65-300A         | 300 s      | 65     | 85       | 0.289 Hz   | (同 QRA codec)        | 77 b  | (同)          | 光散乱、最深AWGN |
| MSK144 | T/R 周期 | 2 (MSK) | 144 | — | LDPC(128, 90) + CRC-13 | 77 b | バースト走査 | `Protocol` 実装ではない |
| JTTY | なし (任意の開始) | 4 | 59 (同期 13 + データ 46) | 31.25 Hz | tail-biting conv r=½ K=10 + CRC-12 | 32 b ソース + フラグ 2 b | 先頭 13 トーン sync | 1.888 s フレーム、NSPS 384 (31.25 ボー)、`Protocol` 実装ではない |

### 3.3 プロトコル別の注記

- **FT8 / FT4 — WSJT-X 3.x で変わったこと、そしてこのクレートが従うもの。**
  `v2.7.0` と `v3.0.0` のタグで読んだ（3.2.0-rc1 も同じ値を持つ）。FT8 は
  SNR の下限と `xsnr2` の打ち切りが **−25 dB**（`FT8_SNR_FLOOR_DB`、以前は −24）、
  `Ft8::AP_MAG_SCALE` が **1.1**（以前は 1.01）、`mlag` が **13**、3 パスで
  パス 2 と 3 は二乗した `|cs|²` メトリック、5 つ目の LLR 変種 `llre`、
  nsync の下限（`> 6`、二乗メトリックのパスでは `> 7`、`Depth::Fast` と `Depth::Normal` では、
  `ndepth <= 2` と同様に `> 8`）を持ち、コンテスト外では `/R` と `TU; ` のメッセージを捨てる
  （#438、#439、§2.6）。FT4 の公開既定値は `sync_min` 1.18、`max_cand` 200
  （#440。`ft4_decode.f90` は 1.2 / 100 から移った）。メッセージパッカは
  `pack77` に従う: CQ 以外のコールの後の `RR73` は応答の
  `MAXGRID4 + 3`（フィールド 32403、v3.3.0-beta3 以降。`CQ ... RR73` はグリッド
  32373 のまま、`R RR73` は `ir = 1` とグリッド。`Pack77Options::grid_rr73` / `EncodeOptions::grid_rr73` は
  そこを WSJT-X 3.2 までと同じグリッド 32373 でパックする。既定はオフ、#781）として送られ、−35..−31 dB のレポートは upstream と
  同じく 101 で折り返し、`/P` / `/R` 付きのコールもパックされる（どちらかが
  `/P` を持てば Type 2）（#464）。
  **OSD は `decode174_91` と同じやり方で走る（#456）。** FT4（と FT8 の AP の段）
  では、BP のあと、BP の 1 反復後と 2 反復後の和に対して OSD をかけ、固定した
  ビットを反転させるテストパターンは飛ばし、CRC は勝者に対して 1 回だけ検査する
  （`bp_llr_zsum_ap_with_scratch` 上の `osd174_91`。#417 以降は基底の選び方まで含めて `osd174_91.f90` の逐行移植で、記録したすべての入力で本家と一致する）。以前は生の
  LLR を探索して全候補で CRC を検査していた: iid ガウス LLR では `osd_depth` 2 の
  呼び出しの **22.6 %** が CRC を通り、`decode174_91` の 5.8e-5 とは桁違いだった
  （修正後は 9.7e-5）。`rx_freq_hz` の 50 Hz 以内では FT4 は 3 つ目の OSD
  スナップショットも取る（`FecOpts::osd_snapshots`、`maxosd = 3`）: スイープ
  20 800 ファイルで 41 件増え、失ったものは無い。OSD 後の `osd_max_errors`
  ゲートは無くなった（[§6](#6-engine-プリミティブ)）。
- **FST4W** (`fst4w`、#649) — `Fst4w120` / `Fst4w300` / `Fst4w900` /
  `Fst4w1800`。FST4 の変調上の WSJT-X の WSPR 型ビーコン。WSJT-X に専用のデコーダはなく、
  `fst4_decode.f90` が `iwspr=1` で動く。4-GFSK、160 シンボル、Gray 写像、同期ブロックは同じで、
  フロントエンド（スロット全体の FFT、`nfqso ± ntol` に対する `get_candidates_fst4`、
  `fst4_sync_search`、4 つのビットメトリック変種）も同じ。違うのは **FEC**
  (LDPC(240, 74)、ペイロード 50 ビットと 74 ビットに対する CRC-24、スクランブラなし:
  `fec::ldpc240_74`。専用の BP ループと、行単位で移植した `fastosd240_74` を、
  上流の `decode240_74_owned` に対して記録した 1 208 入力で確認し、完全一致)、**メッセージ**
  (pack77 のタイプ 0.6、`i3=0, n3=6`: `CALL GRID4 DBM`、`PFX/CALL DBM`、`CALL/SFX DBM`、
  `<CALL> GRID6`。`msg::wsjt77::pack77_wspr`。`genfst4` に対して 1 201 メッセージで完全一致)、
  **ラダー** (`fst4w::decode`): LLR 変種ごとに Keff 66 (`maxosd=2, norder=3`)、
  `Depth::Deep` ではその後 Keff 50 (`maxosd=1, norder=4`)。Keff 50 には CRC がないので、
  **既知コール一覧の空でない項目がメッセージに含まれる**ときだけ受理する
  (beta1 の修正。rc1 は空の項目にも一致した)。Keff 66 がタイプ1メッセージを復号すると、
  その `CALL GRID` が一覧に加わる (100 項目、古いものから押し出す)。一覧は候補間の状態なので、
  FST4W は候補を1つずつ処理する (FST4 は並列)。実行をまたぐ保持は
  `Decoder::wcalls()` / `set_wcalls()` で、WSJT-X が `fst4w_calls.txt` に保存するのと同じ。
  a-priori デコードはない。行は `(text, hash22)` で重複排除する: コールが未解決の2局は
  どちらも `<...> PM95AA` と読め、区別するのが `Decoded::hash22`。
  `DecodeParams::rx_freq_hz` / `tol_hz` が窓 (`nfqso`、`ntol`)、レジストリは 1500 ± 100 Hz を公開する。
  `Depth` は `ndepth`: Deep で Keff 50 が加わり、Normal は `i0 ± 1` の再試行を保ち、
  Fast はどちらもない。根拠: `tests/fst4w_decode.rs` — 合成した 7 行が `jt9 -W` と一致
  (再現率 7/7、`max_extra` 0)。WSJT-X 付属の `201230_0300.wav` (FST4W-1800、43 MB、
  同梱せず、`$WSJTX_SAMPLES_DIR`) は 1433 Hz に `DL0HOT JO60 30`、dt 0.28 (`jt9` は 0.3)、
  SNR −43.9 (−44) を 3.0 秒で出す。上流との意図的な差は `fst4w/decode.rs` に列挙してある:
  FST4 パイプラインの 1 つ厳しい `nsync` 判定 (FST4W では未測定)、ハッシュは受理した
  メッセージからのみ学習すること、重複候補のどれが残るか。さらに `pack_text` は
  先頭の空白を正しく取り除く (`genfst4.f90:40-43` は 2 つ目以降で文字を食う)。
  組込みは対象外: 1800 s のスロットは 2160 万点の FFT が要る。
- **FST4** — LDPC(240, 101) + 24 bit CRC (`fec::ldpc240_101`)。BP/OSD
  のコードは LDPC サイズが変わっても同じなので、新規なのはパリティ
  検査行列・生成行列と符号寸法だけ。実装済みの 7 sub-mode
  (15, 30, 60A, 120, 300, 900, 1800 s) は `NSPS` / `SYMBOL_DT` / `TONE_SPACING_HZ`
  のみが異なり (FST4-15 だけ `TX_START_OFFSET_S` も 1.0 s ではなく 0.5 s)、
  `fst4_submode!` マクロが生成する。FST4-900 と FST4-1800 は上流の `nfft1`
  (`6480·1664` と `6426·3360`) を使う。スロットより 1 シンボル弱短く、上流も末尾を捨てる。
  sweep コーパスはない (数十 GB になる)。根拠は `tests/fst4_long_period.rs`:
  テスト内で合成したケースに、同じサンプルで `jt9 -7 -p T` を走らせ、3 行を残した
  (3 行とも復号し、余分なし。#649)。**OSD は (240, 91) 部分符号を
  探索する**。`fst4_decode.f90:478`（`decode240_101(llr, Keff=91, …)`）と同じで、
  メッセージと先頭 14 個の CRC ビットだけが自由で、最後の 10 個の CRC ビットは
  符号にカスケードされる（`ldpc240_101::FST4_KEFF = 91`、`osd::PartialCrc`）。
  upstream 自身の `decode240_101` で、1 点あたり 4000 回の BPSK/AWGN では、
  振幅 1.0 / 0.9 / 0.8 で 3432 / 2071 / 593 を回収し、101 ビット全部が自由な
  場合の 2903 / 1231 / 211 を上回る。約 0.5 dB である。CRC-24 は OSD の勝者に
  対して 1 回だけ検査する（`osd240_101.f90:285`）。検出に使えるのが 14 ビット
  なので、呼び出しあたりの誤符号語率は FT8 の 2⁻¹⁴ であり、そのため
  `FrameDecodable::REQUIRES_UNPACK`（FST4 は true）は、77 ビットがアンパック
  できないデコードを、`fst4_decode.f90:570` と同じく拒否する。`jt9 -7 -d3` に
  対する tier C、20 グループ: 交差は −0.07 dB（このクレートから `jt9` を引いた
  値。以前は +0.18）、想定外のデコードは 27 件（以前は 99 件、`jt9` は 7 件）
  （#456）。
  `noise_blanker` extra は WSJT-X の **NB** である（[§2.5](#25-extras-と-decoder-の外にあるプロトコル)）:
  1 秒に 20 回のフルスケールのクリックを入れた FST4-15 の 50 スロットで、
  これ無しでは 0 件、ここでは 29 件、`jt9` は NB 2 % で 27 件（#469）。
- **WSPR** — `ConvFano` は WSJT-X `lib/wsprd/fano.c` の移植、
  `Wspr50Message` は Type 1 / 2 / 3 を実装。`wspr` モジュールは
  120 s スロットの coarse search を妥当な時間で回すため四半シンボル
  粒度のスペクトログラムを追加する。
- **JT9 / JT65** — JT9 の `ConvFano232` は WSPR の `ConvFano` と
  206 bit 符号語フレーミングだけが異なり、いずれも 72 bit `Jt72Codec`
  に接続する。JT65 の `Rs63_12` は
  Karn の Berlekamp-Massey による消失対応復号を提供する。
- **Q65** — GF(64) 上の QRA (`fec::qra::QraCode` + 具象コード
  `fec::qra15_65_64::QRA15_65_64_IRR_E23`)。アプリケーション層は 13
  情報シンボルに CRC-12 を付与し、65 シンボルの符号語から CRC 2
  シンボルを puncture して 63 チャネルシンボルを実送信する。10
  sub-mode は `NSPS` とトーン間隔 (×1…×16) のみが異なり、すべてのデコード戦略
  は同じ QRA codec を共有する。デコーダのメトリックは
  `q65_init` と同じく puncture 後の符号化率 13/63 を使う（以前は 15/65 で 12 %
  高かった）。またすべてのリスト復号は `q65_dec1` と同じく `plog > PLOG_MIN`
  （−242）と非ゼロのメッセージを要求する。
- **JTTY** — [§3.1](#31-プロトコル毎の汎用-vs-専用) の脚注と
  [§2.5](#25-extras-と-decoder-の外にあるプロトコル) を参照。定数は trait 定数
  ではなく `jtty` にある（`NSPS`、`SYNC_SYMBOLS`、`FRAME_SYMBOLS`、
  `MAX_FRAMES` = 16）。GFSK パルスは `engine::dsp::gfsk` ではなく `jtty::tx` に
  ある独自の 1 始まりのものを持つ: このパルスは #482 まで 1 サンプル早く、
  JTTY の波形チェック（upstream に対して 4.9e-2）がそれを暴いた。

### 3.4 デコード戦略

どのプロトコルも同じ基本フローを走るが、その周りを包む*戦略*が異なり、`Depth`
（[§2.2](#22-decodeparams-と-depth)）が `ndepth` と同様にそれを選ぶ。
大半は単一パスである。1つの FEC フレームに対して複数の並列受信系を
持つのは Q65 だけで、MSK144 はスロットモデル自体をバースト走査に
置き換え、JTTY は逐次入力の受信器に置き換えている。

| プロトコル | `Depth` ごとの戦略 | 任意（extras とパラメータ） |
|----------|-----------|-----------|
| **FT8** | `Fast` はフラット SIC 2 ラウンド・OSD なし、`Normal` / `Deep` は `SicEarly` | `Tuning::strategy`（`SinglePass`、`SicRounds(n)`、`SicEarly`）、QSO 文脈または `ap_hint` からの AP iaptype ループ (1–12、`grid_rr73` では 13 も)、**a7 / a8 リストデコーダ**（pass id 30 / 31。FT8 の全戦略の最後に走る。a7 は `a7` extra と `SlotInput::period`、a8 は MyCall・HisCall・HisGrid と `rx_freq_hz`）、`sniper` |
| **FT4** | `Fast` は単一パス・OSD なし・AP なし、`Normal` は `SicRounds(3)`、`Deep` は OSD 付きの `SicRounds(3)` | `Tuning::strategy`（`SinglePass`、`SicRounds(n)`）、フルスロット・コヒーレント sync (`sync2d`) |
| **FST4** | 全 depth で単一パス BP + OSD、`Normal` から `i0 ± 1` のタイミング再試行 | フルスロット2段コヒーレント sync 探索、`noise_blanker`（固定 % またはスイープ） |
| **WSPR** | 四半シンボル・スペクトログラム走査の上で、wsprd の `-qB` / `-C 500 -o 4` / `+ -d` の各パス | `max_cycles_per_bit` |
| **JT9** | `jt9` の候補段: `sync9` の 0.732 Hz ビンを低い側から順に試す。`ccflim` と Fano limit は depth ごと。`rx_freq_hz` では Rx 周波数パスを先に | — |
| **JT65** | 減算付きの 2 / 2 / 4 パス。depth の `nvec` 回の試行を持つ確率的 Chase デコーダ | `chase`（RS 消失復号は `jt65::decode_candidate` の `Jt65Strategy::Erasures`） |
| **Q65** | `(Δf,Δt,b90)` グリッド + Lorentzian フェージング BP（スキャン）、グリッドの労力は depth で決まる | AP ヒント、明示的な高速フェージング、AP リスト、平均、**q3** リスト復号、Max Drift、Pileup、EME 遅延（[§2.5](#25-extras-と-decoder-の外にあるプロトコル)） |
| **MSK144** | T/R 周期全体のバースト走査 | — |
| **JTTY** | ストリーミング: sync サーフェス、候補、4 段の list-WAVA ラダー、ゲート。デコードしたフレームを減算し、遡及再スイープし、フレームをメッセージに組み立てる | `Params::subtract` をオフ（単一信号の受信器） |

**事前情報デコード (AP) は sniper の機能ではなく一般の選択肢である。**
AP は候補ごとの ladder の最後の一段である — FT4 と FST4 全サブモードでは
`process_candidate_basic` の、FT8 では FT8 自身の ladder の。
`msg::pipeline_ap` は仮説生成だけで自前のエンジンを持たない。かつて偶然 sniper と結合しており、それがデコードの
大半を失わせていた — 一般の選択肢である理由は
[`DESIGN_RATIONALE.md` §6](../notes/DESIGN_RATIONALE.md#6-wide-band-is-the-main-path)、実測は
[`CHANGELOG-0.11.md`](../historical/CHANGELOG-0.11.md) にある。

**Q65 の戦略** — どのブロックでどれが走るか、q3 リスト復号、平均、Pileup、Max Drift、時間窓と
EME 遅延、履歴とコーラーのヘルパ — は
[§2.5](#25-extras-と-decoder-の外にあるプロトコル)にある。

---

## 4. モジュールとクレートの地図

公開面は意図して広い: このクレートはアプリケーション（受信・デコード・送信）と、プロトコル実装者（既存のトレイト・
コーデック・DSP の上に新しいモードを作る人）の両方に使われるので、両者を分けるために何かを隠したり動かしたりは
しない。3 つの層が見る場所を示す。下のツリーは各モジュールに層を付けてある。

| 層 | 用途 | モジュール |
|---|---|---|
| **A: アプリケーション** | 受信・デコード・送信 | `prelude`、`decoder`、`encoder`、`iq`、`slotgrid`、`registry`、`msg`（コーデック、`Decoded`、`ApHint`、`CallsignHashTable`）、クレートルートのプロトコル ZST。MSK144 と JTTY は各自のモジュール（`msk144::decode::Stream`、`jtty::rx`、`jtty::pack`、`jtty::tx`） |
| **P: プロトコル実装** | 新しいモード | ルートのトレイト（`ModulationParams`、`FrameLayout`、`Protocol`、`FecCodec`、`MessageCodec`、`SyncFrontEnd`）、`decoder::Decodable`、`engine::tx`（`FskWaveform`、`message_to_tones`、`synthesize*`）、`fec::*` |
| **B: 部品** | 段の差し替え、組込み | `engine::{dsp, sync, sync2d, llr, equalize, spectrogram, search, …}`、プロトコル内部（`ft8::decode_block`、`*::search`、`*::ddc`、`*::rx`） |

`engine::pipeline` は `pub(crate)` で、`mfsk_core::__internal` の外のどのパスも feature に依存しない。それが作る結果・深さ・予算の型（`DecodeResult`、`DecodeStrictness`、`DecodeDepth`、`LlrEffort`、`FftCache`、`BudgetCheck`、`BudgetReport`）は `engine::frame` にある（#693）。複数のパスから届く項目は、実装がある場所に残す:
プロトコルモジュールは自分が組み上がる共有部分を再エクスポートし、親モジュールは子を平らに見せる。

```text
mfsk_core
├── prelude.rs        [A] `use mfsk_core::prelude::*;` — Decoder · AnyDecoder · DecodeParams · SlotInput · Row · encode · Encoded ·
│                     TxAudio · IqReceiver · Mode · Decoded · ApHint …（プロトコル ZST はルートのまま）
├── encoder.rs        [A] encode / encode_with → Encoded（mode()、tones()、text()、hashed_calls()）、synthesize。Mode 上の 1 つの呼び出し、FFT 不要
├── engine/           [P, B] Protocol trait 群、DSP、sync、LLR、equaliser、pipeline
│   ├── protocol.rs     [P] ModulationParams / FrameLayout / Protocol / FecCodec / MessageCodec
│   ├── dsp/            resample · downsample · gfsk · cpfsk · envelope · subtract ·
│   │                   msk · analytic · ddc · fir_decimate · polyphase · dotprod ·
│   │                   symbol_fft · blanker · 固定小数点 FFT カーネル
│   ├── fft.rs          FftPlanner トレイトと extern factory (EMBEDDED.md 参照)。スレッドごとのプランナ `with_planner`
│   ├── scalar.rs       Q-format 固定小数点スカラ型
│   ├── sync.rs         coarse_sync / refine_candidate
│   ├── sync2d.rs       FT4 / FST4 フルスロット・コヒーレント sync 探索
│   ├── search.rs       SearchParams / SyncCandidate / SearchWindow — WSPR、JT9、
│   │                   JT65、Q65 が共有する粗探索 (#394)
│   ├── gray.rs         gray / inv_gray、幅をパラメータ化 (`igray.c`) — JT65、JT9
│   ├── ft4_coarse.rs   FT4 の粗候補生成
│   ├── baseline.rs     スペクトルのベースラインフィット (FT4 / FST4 正規化)
│   ├── llr.rs          symbol_spectra / compute_llr / sync_quality
│   ├── equalize.rs     equalize_local (トーン毎 Wiener)
│   ├── spectrogram.rs  Spectrogram 構築/スコアリングカーネル — JT9, JT65, Q65
│   │                   (WSPR は独自実装を維持 — fixed-point FFT backend +
│   │                   baseline-fit 正規化という実質的な差異があるため)
│   ├── interleave.rs   bit-reversal interleave_bitrev/deinterleave_bitrev
│   │                   — WSPR, JT9 (JT65 は別アルゴリズム — 7×9 行列転置
│   │                   — のため jt65/ に独自実装を維持)
│   ├── tx.rs           [P] message_to_tones / info_to_tones、FskWaveform、および
│   │                   synthesize / synthesize_into / synthesize_i16 / synth_len
│   ├── frame.rs        [A] DecodeResult / DecodeStrictness / DecodeDepth / LlrEffort / FftCache / BudgetCheck / BudgetReport
│   └── pipeline.rs     decode_frame / decode_frame_subtract / process_candidate_basic
│                       (pub(crate) 内部実装 — 呼び出しは
│                       decoder::Decoder 経由)
├── decoder/          [A] 公開デコード API — §2
│   ├── mod.rs          Decoder<P> / Decodable / SlotInput / Audio / Row / RowDetail / SlotResult
│   ├── params.rs       DecodeParams / Depth / Station / QsoContext / ApMode / Contest / SearchTuning
│   ├── frame.rs        FT8 / FT4 / FST4: Ft8Extras · Ft4Extras · Fst4Extras、Tuning、戦略、QSO 文脈 AP
│   ├── slow.rs         WSPR / JT9 / JT65: それぞれの extras と状態
│   ├── q65.rs          Q65Extras / Q65State（平均）
│   └── any.rs          AnyDecoder / AnyExtras / Unsupported
├── slotgrid.rs       [A] SlotGrid · SampleClock · ClockChange · SlotCutter — UTC スロット算術、整数のみ、no_std
├── fec/              [P] FecCodec 実装群
│   ├── ldpc/           LDPC(174, 91)  — FT8, FT4 (bp.rs / osd.rs / params.rs / tables.rs)
│   ├── ldpc240_101/    LDPC(240, 101) — FST4、uvpacket (punctured)
│   ├── ldpc_128_90/    LDPC(128, 90)  — MSK144
│   ├── conv/           ConvFano r=½ K=32 — WSPR、ConvFano232 — JT9 (fano.rs)
│   ├── rs/             RS(63, 12) GF(2⁶) — JT65
│   ├── qra/            Q-ary RA codec ファミリ — Q65
│   │   ├── code.rs       汎用 QRA エンコーダ + 非二進 BP デコーダ
│   │   ├── q65.rs        Q65 ラッパー (CRC-12 + puncturing) + リストデコード
│   │   ├── fast_fading.rs ドップラー拡散対応 intrinsic metric
│   │   ├── fading_tables.rs Gaussian / Lorentzian キャリブレーション表
│   │   ├── npfwht.rs      非二進 Walsh-Hadamard 変換ヘルパ
│   │   └── pdmath.rs      確率領域 BP 数値計算ヘルパ
│   └── qra15_65_64/    QRA15_65_64_IRR_E23 の符号インスタンス
├── msg/              [A] メッセージコーデックと公開の出力行
│   ├── decode_request.rs フレーム系のリクエストビルダー — crate 非公開（`internal-testing` で `__internal` から再エクスポートする）。`decoder` が駆動する
│   ├── decoded.rs      Decoded — モード共通の出力行
│   ├── wsjt77.rs       77 bit WSJT メッセージ — FT8, FT4, FST4, Q65, MSK144。`pack77_message`（WSJT-X のメッセージ全体のパッカー）
│   ├── wspr.rs         50 bit WSPR Types 1 / 2 / 3
│   ├── jt72.rs         72 bit JT メッセージ — JT9, JT65
│   ├── callsign28.rs   共有 base-37/36/10/27³ コールサイン pack/unpack
│   ├── q65.rs          77 bit <-> 13×GF(64) symbol パッキング (QRA codec 用)
│   ├── ap.rs           ApHint — a-priori ヒントビルダー
│   ├── pipeline_ap.rs  AP 仮説生成 (77-bit 系プロトコル)
│   ├── packet_bytes.rs PacketBytesMessage — バイトペイロード例示コーデック
│   └── hash_table.rs   コールサインハッシュテーブル
├── registry.rs       [A] PROTOCOLS 静的配列 + ProtocolMeta + by_id / by_name
├── iq/               [A] 広帯域 IQ 入力 — §2.7: IqToAudio（1 チャンネル → 12 kHz USB 音声、120 dB）、IqReceiver（N チャンネルを
│                     UTC の CompletedSlot に切る。デコードはしない。`Channelizer::Direct` か `Pfb`）、PfbChannelizer（ポリフェーズフィルタバンク）
├── ft8/              [A: ZST、B: 残り] FT8 ZST + decode + decode_block + wave_gen
│   ├── list_decode.rs  WSJT-X の a7 / a8 リストデコーダ (pass id 30 / 31)
│   └── acquire.rs      実電波の音声からの cold スロット位相取得 (#356)
├── ft4/              FT4 ZST + decode
├── fst4/             FST4 ファミリ — 5 sub-mode ZST (15/30/60A/120/300) + decode
├── wspr/             WSPR ZST + decode + synth + spectrogram search + ddc
├── jt9/              JT9 ZST + decode
├── jt65/             JT65 ZST + decode (+ 消失対応 RS、chase)
├── q65/              Q65 ファミリ — 10 sub-mode ZST + decode + synth
│   ├── candidate.rs    Q65Candidate、decode_candidate（既知の位置でのデコード）— §2.5
│   ├── decode_request.rs 広帯域・マルチ周期のリクエスト（crate 非公開）、SniperRequest（非推奨）— §2.5
│   ├── search.rs       default_search_params、eme_delay_late_sec
│   ├── ap_list.rs      full-AP 符号語リスト (`q65_set_list`)
│   ├── hist.rs         Q65History (`q65_hist`)
│   ├── contest.rs      Q65Callers、contest_codewords (`q65_hist2` / `q65_set_list2`)
│   └── q3.rs           q3 リスト復号 (`q65_dec0` のリスト分岐。クレート内部用)
├── msk144/           MSK144 — Protocol 実装なし、独立トップレベルドライバ
├── jtty/             JTTY — Protocol 実装なし (スロットが無い)。ワイヤ形式、フレームデコーダ、逐次受信器
│   ├── source.rs · crc.rs · tbcc.rs   32 bit 文法、CRC-12、tail-biting エンコーダ
│   ├── pack.rs · tx.rs                テキスト → 最少の atom → トーン → 音声
│   ├── trellis.rs · correlate.rs · ladder.rs · subtract.rs   list-WAVA デコーダ、相関器、ラダー、減算
│   └── dsp.rs · rx.rs · assemble.rs   (FFT feature) 窓デコーダ、`Stream`、フレーム → メッセージ
└── uvpacket/         非 WSJT 応用例 — 4 sub-mode ZST、独自 tx/rx
```

各プロトコルモジュールは同名のフィーチャーフラグで gate されている。`engine`、`fec`、`msg`、`encoder`、`prelude`、`registry` は
常時利用可能（`decoder` は FFT バックエンドが要り、`prelude` はそのビルドにあるものを出す）。プロトコルモジュールの層は
`ft8/` に一度だけ付けた: 各 ZST は層 A、残りは層 B。`msk144/` と `jtty/` は表に挙げたモジュールを通して層 A である。

### 規約

- **ビルダーの名前。** 単純なパラメータ struct には素の名前（`DecodeParams::band`、`SlotInput::budget`、
  `TxAudio::amplitude`、`EncodeOptions::q65_copied_last_tx`）、振る舞いを持つ型には `with_`
  （`ApHint::with_call2`、`Decoder::with_extras`、`IqReceiver::with_clock`）。
- **`#[non_exhaustive]`** は増えると分かっている型に付く: `Default` かコンストラクタで作り、フィールドを代入する
  （[§1.3](#13-013-からの移行)）。
- **エラー**は `Display` + `core::error::Error`（`std` なしでも）。**公開型はすべて `Debug`** で、サンプルやスペクトルの
  バッファを持つ型は中身でなくその長さを出す。
- **2 つの層に同じ名前が出ない:** `registry::Mode`（アプリケーション）に対し `uvpacket::UvMode`、`decoder::Station` に対し
  `jtty::testsig::Transmission`、`Depth` は持つ全モードで `decoder::Depth` ひとつ。

### ワークスペースのクレート

ルート `Cargo.toml` の `[workspace] members`:

| クレート | 責務 | 公開 |
|---------|------|------|
| `mfsk-core` | ライブラリ本体。ホスト (rustfft) または差し替え可能な FFT バックエンドで `no_std` + alloc。他はすべてこれの消費者。 | **する**（crates.io） |
| `mfsk-ffi` | 全プロトコルを覆う C ABI: `libmfsk.{so,a,dylib}` とコミット済みの `mfsk.h`。[`BINDINGS.md`](BINDINGS.ja.md) 参照 | しない |
| `mfsk-ffi-abi` | `mfsk-ffi` が再輸出する共有の `#[repr(C)]` mode / status / params / row 型（issue #205） | しない |
| `hosttest/mfsk-app-shared` | `embedded-poc/mfsk-app-shared` のホストで検査可能な部分を通常の `cargo test` で走らせる | しない |

4 つとも `workspace.package.version` が唯一の版の出所である。

ホストの `cargo build` が stable ツールチェーンでコンパイルしようとして
失敗するため、意図的にワークスペース**外**に置いてあるもの:
`embedded-poc/`（M5Stack ESP32 ボード向けの独立した Cargo プロジェクト群。
いずれも `mfsk-core` に path 依存する — [`EMBEDDED.md`](EMBEDDED.ja.md)）と
`bench/wasm/`（wasm-bindgen ハーネス、issue #208）。

`bindings/kotlin/` と `bindings/swift/` は Rust ではないのでどちらの
リストにも無い — [`BINDINGS.md`](BINDINGS.ja.md) 参照。

FT8 専用の小さな組込 C ABI だった `mfsk-ffi-ft8` は 0.11.0 で**退役**した。
ESP-IDF の消費者はどのみち Rust の staticlib シムを必要とし（純粋な C は
`extern "Rust"` の FFT planner シンボルを定義できない）、どうせ Rust を
書くなら `mfsk-core` を直接呼ぶ方が単純だからである。

#### `FecCodec` はシンボル粒度から独立

`FecCodec` trait の表面 (`engine/protocol.rs`) は **bit** で語る:
`&[u8]` info / codeword、`&[f32]` bit-LLR、`K`・`N` も bit 単位。
FEC の系統のうち 2 つ — JT65 の Reed-Solomon over
GF(2⁶) と Q65 の QRA over GF(2⁶) — は非二進符号で、bit 単位の
trait API を満たすために `encode` の中で bit ↔ シンボル変換を
内製している。それぞれの本来のシンボル単位デコードは
`decode_soft` の外側に置かれていて、`Q65Fec::decode_soft` は仕様
として `None` を返し、実際の Q65 デコードは GF(64) 確率ベクトル上で
`fec::qra::Q65Codec` を介して実行される。`K` / `N` を bit で数えて
おくことで、二進・非二進どちらの符号にも
`FecCodec::N ≤ N_DATA × BITS_PER_SYMBOL` という横断的不変条件
（[§8](#8-ランタイムレジストリと-trait-面の検証)）が同じ式で成り立つ。

---

## 5. `Protocol` トレイト階層

このクレートはボトムアップに読むとよい。どのプロトコルにも依存しない
**汎用コア**があり、各プロトコルはそのコアのどの部品を使うかを選ぶだけの
薄いプラグインである。

1. **`engine/`** — プロトコル非依存の DSP・同期・LLR・イコライザ・復号
   パイプライン。ここの関数はすべて `P: Protocol` に対して汎用で、
   プロトコルの定数を読むだけ。プロトコル毎の分岐は一切持たない。
2. **`fec/`** — 前方誤り訂正コーデック群。それぞれ `FecCodec` の実装。
3. **`msg/`** — メッセージコーデック群 (それぞれ `MessageCodec` の実装)
   と、パイプラインを駆動する crate 非公開のリクエストビルダー。
   **`decoder/`** はその上にある: `Decoder<P>`（§2）が WSJT-X のパラメータブロックを
   それらのビルダーに対応づけ、周期をまたぐ状態を持つ。
4. **プロトコル**は 3 つの合成可能な trait を実装する zero-sized type で、
   持つのは定数と 2 つの関連型の選択 — `type Fec` と `type Msg` — および
   `SYNC_MODE` だけである。プロトコルを追加するという行為はそれで全部である。

デコード時、これらの層は 1 つの受信フローとして実行され、実装済みの
すべてのプロトコルが共有する:

```text
┌─────────┐  coarse_sync   ┌──────────────┐  refine_candidate  ┌──────────┐
│ samples │ ─────────────▶ │  candidates  │ ─────────────────▶ │ candidate│
│ i16/f32 │  (FFT/Costas)  │ (f, dt, snr) │   (fine sync)      │ refined  │
└─────────┘                └──────────────┘                    └────┬─────┘
                                                                    │  symbol_spectra
                                                                    ▼
                  ┌─────────────┐  compute_llr  ┌──────────────┐  equalize_local
                  │   LLR vec   │ ◀───────────  │     cs[]     │ ◀──────────┐
                  │  (4 vars)   │   (per WSJT)  │   Complex    │ (per-tone  │
                  └──────┬──────┘               │  per-symbol  │  Wiener)   │
                         │                      └──────────────┘            │
                         │  P::Fec::decode_soft  (LDPC BP / Fano / RS /     │
                         │                        QRA-symbol-level)         │
                         ▼                                                  │
                  ┌─────────────┐                                           │
                  │ info bits   │                                           │
                  └──────┬──────┘                                           │
                         │  P::Msg::unpack                                  │
                         ▼                                                  │
                  ┌─────────────┐                                           │
                  │ message txt │ ──── (subtract for next iter) ────────────┘
                  └─────────────┘
```

トレイト:

<!-- 非コンパイル: 同名 trait をここで再宣言しても実際の定義との
     整合性チェックにはならない (下の worked example は実物の
     trait を import して impl するのでドリフトすれば壊れる)。
     `engine/protocol.rs` を変更したら手動で追随させること。 -->

```rust,ignore
pub trait ModulationParams: Copy + Default + 'static {
    const NTONES: u32;
    const BITS_PER_SYMBOL: u32;
    const NSPS: u32;              // samples/symbol @ 12 kHz
    const SYMBOL_DT: f32 = Self::NSPS as f32 / 12_000.0;   // derived; nothing overrides it
    const TONE_SPACING_HZ: f32;   // required: tone_spacing_hz(Self::GFSK_HMOD, Self::NSPS), times Q65's 2^(letter-1)
    const GRAY_MAP: &'static [u8];
    const GFSK_BT: f32;
    const GFSK_HMOD: f32;
    // Defaulted knobs — a protocol overrides only what its WSJT-X
    // counterpart does differently (`engine/protocol.rs`):
    const LLR_SCALE: f32 = 2.83;
    const LLR_NSYM_MAX: u32 = 3;                    // FT4 4, FST4 8
    const LLR_NSYM_MID: Option<u32> = None;         // FST4 Some(4): the nsym=4 rung
    const INFO_SCRAMBLE_RVEC: Option<&'static [u8]> = None;  // FT4, FST4: the 77-element rvec
    const SPECTRUM_WINDOW: SpectrumWindow = SpectrumWindow::Rectangular;  // FT4 Nuttall4
}

// The coarse-sync front end's geometry; only FT8, FT4 and FST4 implement it.
pub trait SyncFrontEnd: Protocol {
    const NFFT_PER_SYMBOL_FACTOR: u32;
    const NSTEP_PER_SYMBOL: u32;
    const NDOWN: u32;
    const LLR_TAIL: LlrTail = LlrTail::OverlapLastData;  // FT8 ContinueIntoNext: ft8b.f90's last nsym-group runs on into the next frame symbol
}

pub trait FrameLayout: Copy + Default + 'static {
    const N_DATA: u32;
    const N_SYNC: u32;
    const N_SYMBOLS: u32 = Self::N_DATA + Self::N_SYNC;   // derived
    const N_RAMP: u32;
    const SYNC_MODE: SyncMode;  // Block(&[SyncBlock]) または Interleaved { .. }
    const T_SLOT_S: f32;
    const TX_START_OFFSET_S: f32;
    const CODEWORD_INTERLEAVE: Option<&'static [u16]> = None;  // no wired protocol sets it
}

pub enum SyncMode {
    /// ブロック型 Costas / pilot 配列が固定シンボル位置に置かれる。
    /// FT8 / FT4 / FST4 が利用。
    Block(&'static [SyncBlock]),
    /// シンボル毎ビット埋込型: 既知の sync vector の 1 ビットが
    /// 各チャネルシンボルのトーン index の `sync_bit_pos` に埋め込まれる。
    /// WSPR が利用 (symbol = 2·data + sync_bit)。
    Interleaved {
        sync_bit_pos: u8,
        vector: &'static [u8],
    },
}

pub trait Protocol: ModulationParams + FrameLayout + 'static {
    type Fec: FecCodec;
    type Msg: MessageCodec;
    type SyncPhasors: SyncPhasors;   // what the Δt search precomputes; `()` except FT4
    const ID: ProtocolId;
    const AP_MAG_SCALE: f32 = 1.01;  // apmag = max|llr| * this; FT8 1.1, FT4 1.1, FST4 1.1 (3.0 onward)
    const DECODE_FFT1_SIZE: u32 = 0; // forward-FFT length over the slot; 0 = no shared downsampler
}
```

### `Decodable`: プロトコルを `Decoder<P>` の背後に置く

<!-- Not compiled: the decode hooks are `#[doc(hidden)]` and crate-internal. -->

```rust,ignore
pub trait Decodable: Sized {
    const MODE: Mode;                        // the registry::Mode this ZST decodes
    type State: Default + Send;              // what upstream keeps across periods
    type Extras: Clone + Default + Send;     // what this library adds, typed per mode
    type Row: Clone + Send;                  // the mode's native result
    // plus hidden hooks: the decode itself, 77-bit unpack against State, learn
}
```

スロットでデコードする全 ZST（26 の WSJT 系モード。`uvpacket`・MSK144・JTTY は含まない）が
実装する。公開 API が汎用化されている対象はこれで、置き換えられた `FrameDecodable` と
ファミリ別のリクエスト型は crate 非公開である。新しいモードは、ここへの impl、レジストリの
`modes!` リストへの 1 行、`any.rs` の `any_decoder!` へのバリアント 1 つを加える。

### トレイト合成の実例

2 つの具体例で、3 つの trait が実際の ZST でどう組み合わさるかを示す。
これらは実物の import した trait に対してコンパイルされるので、trait 面が
ドリフトすれば壊れる。

**FT4** — 標準的なブロック Costas 系。`Fec` と `Msg` は FT8 と共有する:

```rust
use mfsk_core::engine::{
    FrameLayout, ModulationParams, Protocol, ProtocolId, SyncBlock, SyncFrontEnd, SyncMode,
    tone_spacing_hz,
};
use mfsk_core::fec::Ldpc174_91; // fec::ldpc から re-export
use mfsk_core::msg::Wsjt77Message;

#[derive(Copy, Clone, Debug, Default)]
pub struct Ft4;

impl ModulationParams for Ft4 {
    const NTONES: u32 = 4;
    const BITS_PER_SYMBOL: u32 = 2;
    const NSPS: u32 = 576;          // 48 ms @ 12 kHz
    // SYMBOL_DT は NSPS から導出される。トーン間隔は h / T。
    const TONE_SPACING_HZ: f32 = tone_spacing_hz(Self::GFSK_HMOD, Self::NSPS);
    const GRAY_MAP: &'static [u8] = &[0, 1, 3, 2];
    const GFSK_BT: f32 = 1.0;
    const GFSK_HMOD: f32 = 1.0;
    // (LLR_NSYM_MAX / INFO_SCRAMBLE_RVEC 等はデフォルト値のままの
    // recall チューニング用パラメータ — 実際の FT4 側の上書き値は
    // `ft4::Ft4` を参照)
}

// 共有の粗同期フロントエンドを通ってデコードするプロトコルだけが実装する。
// 下で実装する `Protocol` が必要。
impl SyncFrontEnd for Ft4 {
    const NFFT_PER_SYMBOL_FACTOR: u32 = 4;
    const NSTEP_PER_SYMBOL: u32 = 2;
    const NDOWN: u32 = 18;
}

impl FrameLayout for Ft4 {
    const N_DATA: u32 = 87;
    const N_SYNC: u32 = 16;            // N_SYMBOLS = 87 + 16 = 103 は導出
    const N_RAMP: u32 = 2;
    const SYNC_MODE: SyncMode = SyncMode::Block(&FT4_SYNC_BLOCKS);
    const T_SLOT_S: f32 = 7.5;
    const TX_START_OFFSET_S: f32 = 0.5;
}

impl Protocol for Ft4 {
    type Fec = Ldpc174_91;          // FT8 と共有
    type Msg = Wsjt77Message;       // FT8 と共有
    // Δt 探索が事前計算するもの。通常は `()`。FT4 本体は
    // `Ft4CoarsePhasors` を持つので、この例とは異なる。
    type SyncPhasors = ();
    const ID: ProtocolId = ProtocolId::Ft4;
}

const FT4_SYNC_BLOCKS: [SyncBlock; 4] = [
    SyncBlock { start_symbol:  0, pattern: &[0, 1, 3, 2] },
    SyncBlock { start_symbol: 33, pattern: &[1, 0, 2, 3] },
    SyncBlock { start_symbol: 66, pattern: &[2, 3, 1, 0] },
    SyncBlock { start_symbol: 99, pattern: &[3, 2, 0, 1] },
];
```

**WSPR** — 3 軸すべてが FT 系と異なる例。`Fec` / `Msg` を新規型に
差し替え、同期は `Interleaved` バリアントで表現する:

```rust
use mfsk_core::engine::{
    FrameLayout, ModulationParams, Protocol, ProtocolId, SyncMode, tone_spacing_hz,
};
use mfsk_core::fec::conv::ConvFano;
use mfsk_core::msg::wspr::Wspr50Message;

#[derive(Copy, Clone, Debug, Default)]
pub struct Wspr;

impl ModulationParams for Wspr {
    const NTONES: u32 = 4;
    const BITS_PER_SYMBOL: u32 = 2;
    const NSPS: u32 = 8192;                  // 約 683 ms @ 12 kHz
    const TONE_SPACING_HZ: f32 = tone_spacing_hz(Self::GFSK_HMOD, Self::NSPS);  // ≈ 1.4648
    const GRAY_MAP: &'static [u8] = &[0, 1, 2, 3];
    const GFSK_BT: f32 = 1.0;
    const GFSK_HMOD: f32 = 1.0;
}

impl FrameLayout for Wspr {
    const N_DATA: u32 = 162;
    const N_SYNC: u32 = 0;                   // sync はデータシンボルに埋込
    const N_RAMP: u32 = 0;
    const SYNC_MODE: SyncMode = SyncMode::Interleaved {
        sync_bit_pos: 0,                     // トーン index の LSB に埋込
        vector: &WSPR_SYNC_VECTOR,           // 162 bit 既知列 (npr3)
    };
    const T_SLOT_S: f32 = 120.0;
    const TX_START_OFFSET_S: f32 = 1.0;
}

impl Protocol for Wspr {
    type Fec = ConvFano;                     // 畳み込み符号 + Fano
    type Msg = Wspr50Message;                // 50 bit メッセージ
    type SyncPhasors = ();                   // Δt 探索の表は持たない
    const ID: ProtocolId = ProtocolId::Wspr;
}

// 説明用のダミー値 — 実際の 162 bit npr3 ベクトルは
// `wspr::decode` 内部の非公開 sync テーブルにある。
const WSPR_SYNC_VECTOR: [u8; 162] = [0u8; 162];
```

### 送信：`FskWaveform`

FSK で送信するプロトコルは `engine::tx::FskWaveform` も実装する。
WSJT-X の2つの送信方式のどちらに属するか、GFSK ならどの形かを示す定数が1つあるだけ（#391）:

```rust,ignore
impl FskWaveform for Wspr {
    const WAVEFORM: Waveform = Waveform::Cpfsk;          // WSPR, JT9, JT65, Q65
}
impl FskWaveform for Ft8 {
    const WAVEFORM: Waveform = Waveform::Gfsk(FT8_GFSK); // FT8、FST4（#726 から `Waveform::Fst4`）
}
impl FskWaveform for Ft4 {
    const WAVEFORM: Waveform = Waveform::Ft4(FT4_GFSK);  // 前後にランプシンボル 1 つずつ
}
```

`engine::tx` に必要なのはこれだけで、`message_to_tones::<P>` が 77 bit
メッセージをトーン列にし（FT8 / FT4 / FST4）、`synthesize::<P>` /
`synthesize_into` / `synthesize_i16` / `synth_len` が上の全モードについて
任意のサンプルレートでトーン列を音声にする。`Cpfsk` は
`TONE_SPACING_HZ` と `SYMBOL_DT` による素の連続位相 FSK で、WSJT-X が
変調器の中で生成するもの。`Gfsk` は `gen_ft8wave.f90` などが事前計算する
整形済み波形。各 `Gfsk` 設定はテストでプロトコル自身の `NSPS`・`GFSK_BT`・
`GFSK_HMOD` と照合しているので、両者がずれることはない。送信が FSK で
ないプロトコル（例として置いている `uvpacket` は π/4-DQPSK）は単に
実装しない。

音声の長さは `N_SYMBOLS` シンボルに、`Waveform::Ft4` なら前後のランプシンボルを足したもの
（`synth_len`）。`N_RAMP` が 0 でないのは FT4 だけで、`gen_ft4wave.f90` は 103 個のトーンシンボルの前後に 1 シンボルずつ
ランプシンボルを置く（105 シンボル、12 kHz で 60 480 サンプル）。レイズドコサイン
ランプも丸 1 シンボル分の長さになる。したがってトーンはバッファの
`synth_lead_samples::<P>(rate)` サンプル目（FT4 は 576、他は 0）から始まる。**バッファは
`tx_buffer_start::<P>(rate)` に置く**（`Encoded::tx_buffer_start`、`ModeMeta::tx_buffer_start_samples_12k`、
C の `MfskModeInfo::tx_buffer_start_samples_12k`、Swift の `txBufferStartSamples12k`、Kotlin も同名）。
WSJT-X 自身の送信機がバッファを出し始める位置、つまり `Modulator::start` の `delay_ms`
（`Modulator.cpp:163-168`、`FrameLayout::TX_DELAY_MS`）。FT4 以外のモードでは `TX_START_OFFSET_S` から
先行分を引いた値で、フレームは DT = 0 に来る（FT8 は 6000、1 秒のモードは 12 000）。FT4 は 3600
（`delay_ms = 300`。0.16.1 から、#749。0.16.0 では 5424）で、トーンは 0.348 s に出て、遅延のない経路なら
DT -0.152 s でデコードされる（この crate のデコーダで測定。`ft4_decode.f90:477` も同じ 0.5 s 基準なので
WSJT-X の受信側も同じ値になるはずだが、`jt9` では試していない）。フレームを DT = 0 に置きたいとき（シミュレータ、
`ft4sim.f90:91`。FT4 は 5424）は `engine::tx::dt0_buffer_start::<P>(rate)` を使う。0.15 までの FT4 は、`gen_ft8wave` と同じ 103 シンボル・
`nsps / 8` ランプの形で、`gen_ft4wave` から -45 dB ずれていた。
`tests/gen_wave_vs_wsjtx.rs` が FT8・FT4・FST4 を WSJT-X v3.3.0-beta6 自身の
生成器と突き合わせる（-88〜-95 dB）。FST4（`Waveform::Fst4`）は `gen_fst4wave.f90` と同じく
先頭と末尾のシンボルを延長せず、ランプは半シンボル。3 つとも位相とキャリアを整数の積算器で持つ（サンプルごとの `f64` はない）。

### Monomorphization がこれを無料にしている

ホットパスの関数はすべて `P: Protocol` を**コンパイル時型パラメータ**として受け取る。rustc が
具象プロトコルごとに 1 コピーずつ monomorphize し、LLVM は完全特殊化
された関数として trait 定数を即値にインライン化する。抽象化のコストは
ゼロ — 生成される FT8 コードは本ライブラリが fork する前の FT8 専用
ハンドコードとバイト単位で同一で、FT4 は共通関数に加えた
マイクロ最適化すべての恩恵を自動的に受ける。

`dyn Trait` はコールドパス専用: FFI 境界と、復号したテキストを
アンパックする `MessageCodec`（候補ごとではなく、デコード成功ごとに 1 回）。

### プロトコルを追加する

`CONTRIBUTING.md` に手順がある。要点を言えば、どれだけの作業になるかは
どれだけ再利用できるかで決まる:

| ケース | 作業 |
|---|---|
| 既存モードと同じ FEC とメッセージ（別の FST4 サブモード） | 数値定数だけが異なる新しい ZST。`Fec`/`Msg` は型エイリアス。汎用パイプライン全体がそのまま動き、`Decodable` の実装（その `State`・`Extras`・`Row`）が `Decoder<P>` の背後に置く |
| FEC が新しく、メッセージは同じ（別サイズの LDPC） | `fec/` にモジュールを追加し `FecCodec` を実装する。BP/OSD/systematic エンコードは LDPC のサイズをまたいで一般化されるので、実際の変更はテーブルと寸法である。`fec::ldpc240_101` が例 |
| どちらも新しい（WSPR） | FEC を追加し、メッセージコーデックを追加し、sync 構造が本当に異なるなら `SyncMode` を拡張する |
| 既存プロトコルのサブモード | `q65_submode!` / `fst4_submode!` マクロが、異なる定数から ZST とその 3 つの trait 実装を生成する。`tests/protocol_invariants.rs` に 1 行足せば拾われる |

FST4-60A は共有コードに一切触れずに追加できた。

---

## 6. engine プリミティブ

### DSP (`mfsk_core::engine::dsp`)

| モジュール | 役割 |
|---|---|
| `resample` | 12 kHz への線形リサンプラ |
| `downsample` | FFT ベース複素デシメーション (`DownsampleCfg`) |
| `gfsk` | GFSK トーン→PCM 波形合成 (`GfskCfg`, `GfskStream`)。3 シンボルのガウスパルスは #482 以降 **1 始まり**で、`gen_ft8wave.f90` / `gen_ft4wave` / `gen_fst4wave` が作るとおり (`tt=(i-1.5*nsps)/nsps`、`i=1..3*nsps`)。以前は `i=0` から走って 1 サンプル早く、FT8 / FT4 / FST4 のあらゆる波形がずれていた（位相誤差は最大 2π·Δf/fs、FT8 で 0.023 rad）。`ft8sim`（v3.2.0-rc1、SNR 99）に対する正規化サンプル誤差の最悪値: 1.3e-2 → 1.2e-4 (`tests/gfsk_vs_wsjtx.rs`)。0.16 からはモードごとのフレーミング（`gen_ft4wave` のランプシンボル、`gen_fst4wave` の半シンボルのランプ）を持ち、パルスは beta6 の多項式、位相は `u64` の積算器。beta6 の生成器に対して FT8 / FT4 / FST4-15 は -95 / -95 / -88 dB（`tests/gen_wave_vs_wsjtx.rs`） |
| `cpfsk` | 素の連続位相 FSK 合成器 — WSJT-X の正の `toneSpacing` の送信ループ、WSPR / JT9 / JT65 / Q65 (`synth_f32`, `synth_f32_into`)。4 つの `tx.rs` がそれぞれ持っていたものを 1 つにした。0.16 からは `Modulator::modulate` のループ（位相を先に進めてから `sin`、`u64` の積算器） |
| `envelope` | WSJT-X の変調器がその 4 モードの送信に掛ける raised-cosine ランプ (`ramp_samples`, `apply_ramp`; #259) |
| `symbol_fft` | `SymbolFft`: フレームの各シンボルで再利用する 1 本の `nsps` 点 FFT。`engine::fft` 経由で計画する — JT9、JT65、Q65 の復調器 (#390) |
| `blanker` | `blanker(audio, nz, ndropmax, npct)`: `blanker.f90` のインパルスノイズブランカで、FST4 の `.noise_blanker()` の背後にある |
| `subtract` | 位相連続最小二乗 SIC (`SubtractCfg`) |
| `ddc` | ストリーミング・デジタルダウンコンバータ (WSPR の組込チャネライザ) |
| `fir_decimate` | `FirStage`（複素 I/Q に対するストリーミング FIR + 間引き）とローパスの設計関数: `design_lowpass`（Blackman、約 74 dB）、および選択度を指定する場合の `kaiser_order` + `design_lowpass_kaiser`（Kaiser、`f64`、`no_std`）。`FirStage::from_taps` は設計済みのプロトタイプを受け取る（#534） |
| `polyphase` | `PolyphaseResampler`（複素 I/Q に対するストリーミング有理比 `L/M` リサンプラ）。`from_prototype` は設計済みのプロトタイプを受け取る（#534） |
| `dotprod` | extern フックが置き換えるドット積カーネル |

いずれもランタイム `*Cfg` 構造体を引数に取る (`<P>` ではない) のは、
FFT サイズなどチューニングが trait 定数だけから単純派生できない
ためで、プロトコルモジュールがモジュールレベル定数を公開している:
`ft8::downsample::FT8_CFG`、`ft4::decode::FT4_DOWNSAMPLE` など。

**Gray code。** `engine::gray::{gray, inv_gray}(n, bits)` は幅 1..=8 に
対する `igray.c` である（`u32` で計算する: C のループのシフトは 4 ビット
から `u8` をあふれさせる）。JT65（6 ビット）と JT9（3）が使い、
FT8 / FT4 / FST4 はプロトコル毎の `GRAY_MAP` テーブルを使う。

### Sync (`mfsk_core::engine::sync`)

* `coarse_sync::<P>(audio: AudioSource, freq_min, freq_max, sync_min,
  freq_hint: Option<f32>, max_cand, grid: RxGrid)` — UTC 整列 2D
  ピーク探索、`P::SYNC_MODE.blocks()` を走査 (FT8 以外向け)。
  `AudioSource` は `Real(&[i16])` か `Complex(&[f32], &[f32])` で、
  `RxGrid` と組にする（通常の PCM なら `RxGrid::real(12_000.0)`）。
* `refine_candidate::<P>(cd0, cand, search_steps)` — 整数サンプル
  スキャン + 放物線サブサンプル補間
* `make_costas_ref` / `score_costas_block` —
  診断・カスタムパイプライン用の生相関ヘルパー
* `sync_power_cv(per_block)` — `DecodeResult::sync_cv` の背後にある母集団の
  変動係数。#414 以降、全プロトコルで定義が 1 つである（FT8 のものは、同じ
  チャネルで FT4 や FST4 の √3 倍だった。これに閾値をかけているものは無い）。

**FT8 は `ft8::decode_block::coarse_sync` のみを経由する。**
`engine::sync::coarse_sync::<Ft8>` を直接呼ぶのは、手組みの非既定用途では
今も正しい経路だが、`Decoder<Ft8>` は内部で
`decode_block::coarse_sync` を経由する。そのため FT8 の coarse-sync の変更が
FST4 の感度曲線を動かすことはない: FST4 は代わりに
`engine::sync::coarse_sync` と `engine::sync2d::fst4_sync_search` を通って
sync に至る。

### Sync2D (`mfsk_core::engine::sync2d`)

WSJT-X から移植したプロトコル専用のフルスロット・コヒーレント探索が
2 系統ある。いずれも symbol 境界で位相をリセットせず 8-symbol
ブロック全体で連続的に位相を積算する **位相連続** Costas 参照信号
(`make_costas_ref_continuous`) を用いて `score_flat_coherent` でスコア化
する — 非コヒーレントな `Σ|z_k|²` パワー和に比べ、sync スコアの SNR 弁別力が
~3 dB 改善する:

* `ft4_sync_search::<P>` と窓指定版の `ft4_sync_search_window::<P>` —
  **FT4 専用**。coarse-sync 候補自身の (しばしば外れる) Δt 推定
  周辺のローカル窓ではなく、スロット全体のダウンサンプル・サンプル
  範囲にわたるコヒーレントな Δt 探索 (`ft4_decode.f90` の
  `isync=1`/`isync=2` ループ、`sync4d.f90` のスコア関数)。
* `fst4_sync_search::<P>` — WSJT-X の
  `fst4_decode.f90:657-925` に対応する FST4 専用の 2 段階フル
  スロット探索。coarse パスはスロット全体 (±1.5 s、step 4、
  周波数 ±12 step × 0.1·baud)、fine パスは ±7 step × 0.02·baud ×
  ±4 サンプル。FST4 の AWGN 感度ギャップを WSJT-X 公称値に対して
  ~0.3 dB まで縮小した (issue #146)。

`engine::sync::coarse_sync::<P>` にも FST4 専用の拡張がある: bin は、既存の
short-time Costas グリッドしきい値を通るか、WSJT-X の
`get_candidates_fst4` を模したフルスロット非コヒーレント 4-tone パワー
チェックをクリアすることで、候補リストに入れる
(`P::ID == ProtocolId::Fst4` でゲート、FT8/FT4 はバイト完全一致のまま)。
単一信号の AWGN sweep では no-op として計測されたが、混雑した広帯域
スキャンでは WSJT-X 準拠のカバレッジ改善として意味がある。

### LLR (`mfsk_core::engine::llr`)

* `symbol_spectra::<P>(cd0, i_start)` — シンボル単位 FFT bin
  (FT8 では中間 `cd0` を割り当てない
  `ft8::decode_block::fill_symbol_spectra` を推奨)
* `compute_llr::<P, T>(cs)`（`T: LlrScalar`、`LlrSet<T>` を返す） — WSJT 式 4 バリアント LLR (a/b/c/d)。
  `nsym ∈ {1, 2, P::LLR_NSYM_MAX}` の相関ラダー仮説から構築され、
  プロトコルが `P::LLR_NSYM_MID` を設定していればその `nsym` での `llre`
  （FST4: 4）も加わる。
  `LLR_NSYM_MAX` のデフォルトは 3、FT4 は 4、FST4 は 8
  に上書き — どちらも自身の WSJT-X bit-metric コード
  (`get_ft4_bitmetrics.f90` / `get_fst4_bitmetrics.f90`) に合わせた値
* `sync_quality::<P>(cs)` — 硬判定 sync シンボル一致数

### Equalise (`mfsk_core::engine::equalize`)

* `equalize_local::<P>(cs)` — `P::SYNC_MODE.blocks()` pilot 観測から
  トーン毎 Wiener equalizer を推定、Costas が訪問しないトーンは
  線形外挿でカバー

### Pipeline (`mfsk_core::engine::pipeline`) と `engine::frame`

`decode_frame::<P>` (coarse sync → 並列 `process_candidate` →
dedupe)、`decode_frame_subtract::<P>` (SIC ドライバ)、
`process_candidate_basic::<P>` (候補単体の BP+OSD) は engine の生関数
である。これらは **`pub(crate)`** で、`internal-testing` では
`mfsk_core::__internal::pipeline` から再エクスポートされる。`Decoder<P>` を使うこと。
それらが返す・受け取る型（`DecodeResult`、`DecodeStrictness`、`DecodeDepth`、
`LlrEffort`、`FftCache`、`BudgetCheck`、`BudgetReport`）は
`mfsk_core::engine::frame` で公開される。`ft8::decode`、`ft4::decode`、`fst4::decode` は
`DecodeDepth`、`DecodeStrictness`、`DecodeResult`、`FftCache` を再エクスポートし
（`LlrEffort` は `ft8::decode` のみ）、`decoder` は `BudgetCheck` と `BudgetReport` を再エクスポートする。

**`DecodeStrictness` (`Strict`/`Normal`/`Deep`) は全プロトコルに等しく
届くわけではない** — `.strictness(...)` が呼び出しに何かをするかどうかを
思い込む前に、どのノブが効くかを確かめること:

| メソッド | 有効な対象 |
|---|---|
| `osd_max_errors()` — OSD 後の硬判定エラー上限、`osd_depth` 別 | **どのデコード経路でもない。** `process_candidate_basic` はもはやどのプロトコルにも適用しない: FST4 が最初に外し (#146)、CRC-24 とアンパック成功 (`REQUIRES_UNPACK = true`、`fst4_decode.f90:570` と同じ) で受理する。FT4 は #456 で続いた。OSD が雑音候補の 22.6 % で誤った符号語を返さなくなったためである (`ft4_decode.f90` にそのようなゲートは無い)。FT8 は一度も呼んだことがない。メソッドは公開 API として、また旧ラダーを写す診断のために残っている |
| `ap_max_errors(locked_bits)` — AP 付きの上限、locked-bit 数で段階化 | FT8 の per-candidate AP ループと、汎用ラダーの AP の段（FT4、FST4 全サブモード）。数値は統一されている (issue #191)。`Normal` は一律 **36** で、`ft8b.f90` の上限（`ft4_decode.f90` には無い）。36 は従来の 30 / 25 に比べ、FT8 スイープで 544 件多くヒットし（+6.2 %、失ったものは無い）、12 800 ファイルあたり 1〜4 件の phantom が増えた (#456)。`Strict` は locked が 55 ビット以上で 20、それ以外は 24。`Deep` は 55 以上で 30、それ以外は 36 |
| `ft8_nharderrors_max()` — FT8 自身の flat（段階化しない）上限、非 AP の BP staircase と OSD フォールバック向け | FT8 (`ft8::decode_block::process_candidates`/`osd_strategy`)。`Normal` は 36 を返し、これは WSJT-X 自身の `ft8b.f90:422` の上限である。`Strict = 22` は issue #72 の先行事例を再利用し、`Deep = 37` は #253 で FT8 スイープ (`MFSK_FT8_SWEEP_STRICTNESS`、AWGN/CCIR 16 セル、レベルと戦略ごとに 320 試行) により 40 から調整し直した値: golden の recall は 37 で既に飽和しており（単一パス 105/320、`.sic_early()` 108/320、40 まで同一）、一方で false accept は増え続けていた（15 → 16、20 → 21） |

### FT8 ブロックデコーダのエントリ (`mfsk_core::ft8::decode_block`)

FT8 モジュールは共有パイプラインの上に並列のエントリ群を持ち、
ホスト・組込で同じ `process_one_candidate_inner` 本体を共有する。
入力は同じで、内側のどのステップを有効にするかが
違うだけ:

* `decode_block` / `decode_block_tuned` — pass-1 BP のみ
* `decode_block_with_ap` / `decode_block_with_ap_tuned` — pass-1 BP
  に続き、`q_thresh` を超える sync quality の候補に対して WSJT-X
  AP iaptype ループ (1–12) を回す。
* `decode_block_into[_tuned]` — 組込 fixed-point エントリポイント
  (`fixed-point` feature)。`decode_block[_tuned]` と同じ形だが、
  `embedded-shared::dual_core` との API 安定性のため
  別名を維持。
* `coarse_sync` / `coarse_sync_with_allsum` — FT8 sync grid 本体
* `fill_symbol_spectra` / `fill_symbol_spectra_goertzel` — 音声から
  直接シンボル毎 FFT を抽出
* `decode_block_low_mem` と `LowMem` は **公開 API ではない** (2026-12-01): `__internal::ft8_low_mem` (`internal-testing`、semver の保証なし)。音声を候補のグループごとに読み直す低メモリのデコードは、
  測定したすべての点で、cells flow の後パスに、費用と再現率の両方で負けており (`docs/notes/P1_P2_DECODER_DESIGN.md` 5.1)、MCU クラスは cells flow を使う (`PROFILES.md` section 0)。
* `fine_sync_at(audio, Ft8Rate, &cands)`、`fill_symbol_spectra_goertzel_at(out, audio, Ft8Rate, ..)`、`refine_candidates_into_at` (固定小数点)、
  `goertzel_window_end_sample_at` — 8 kHz の音声でボードの経路の部品を動かす形 (S3 の流れ。12 kHz の関数は、これの `Hz12000`)。固定小数点の
  スペクトログラムも `Ft8Rate` を取り、8 kHz の FFT は `Plan2560Sc16` (256 x 10)。今のところホストのみで、ボードは使っていない。
* `coarse_sync_gated(src, Ft8Rate, &GatedSearch, bands)` / `coarse_sync_gated_spec(&Spectrogram, &GatedSearch)` — hard sync ゲート。
  `PcmSource` から、または既に持っているスペクトログラム (ボードのストリーミング用: `GatedSearch::fill(SpecFill)`
  が測定済みの行数を伝える) から。どちらも `GatedSearch::new(freq_min, freq_max, sync_min, keep)` を使い、
  `.lag_s()`、`.fill()` がオプション (`bands` はスペクトログラムを何帯域に分けて作るか。1 帯域ごとに音声を 1 回読む)。各関数の doc に、どれを読むかを書いてある。
* `coarse_sync_gated_cells(src, Ft8Rate, &GatedSearch, bands)` / `decode_block_cells(audio, Ft8Rate, &GatedSearch, max_cand, depth)` / `HalfDbCells`
  (`fixed-point`、`Hz8000` のみ: ほかのレートでは `None`) — 候補ごとに計算せず、探索が採点した半 dB セルから**シンボルスペクトルを読む** S3 の流れ。
  探索は `ft8_lib` の統計 (ここでは `coarse_sync_gated` と同じ候補を返す) で、そのセル `HalfDbCells` (1 セル 1 バイト、電力の 0.5 dB 単位、200-3000 Hz で 172 KB) を残す。
  セルはバイトの demux で 1 帯域に作る。`decode_block_cells` は先頭 `max_cand` 個をグリッド位置 (3.125 Hz、80 ms: fine sync なし) でデコードし、
  デコードできなかった候補には、Costas トーンが指す位置が 4 分の 1 セル以上ずれていれば 2 回目を試す。**`decode_block` のデコードではない**
  (WSJT-X からの意図的な逸脱。リトライは `ft8dec` のもの)。60 スロット (`20m_busy` 38 + 22 録音) で、`jt9` と `ft8dec` の一覧の和集合 (1 409) に対して、
  15 / 30 候補で 765 / 1 035 件を見つける (`fine_sync_at` の流れは 769 / 1 036)。命令数は **165 / 382 M 対 295 / 549 M** (ホスト)、ピークヒープは 258 KB 対 422 KB。
  `jt9` の一覧だけでは 754 / 1 001 対 761 / 1 009。`snr_db` はセルの振幅から計算し、**検証していない** (`fine_sync_at` の流れより約 1.3 dB 低い)。
  ノイズ専用スロット (tier C) は未実施。`DecodeResult::sync_score` は探索の整数スコア (0.5 dB 単位)。
* `decode_block_cells_sic(audio, Ft8Rate, &GatedSearch, max_cand, depth, passes)` (`fixed-point`、`Hz8000` のみ: ほかは `None`) — `decode_block_cells` に
  **`ft8dec` の減算パス**を付けたもの。0 パス目のあと、復号済みの信号を、音声を読みながら引く (スロットのコピーなし、FFT なし: GFSK の参照をシンボルごとに相関し、
  その振幅をシンボル中心の間で補間し、1.5 シンボル遅れて引く)。残差のセルを作り、前のパスが加えた信号から ±18 セル (56 Hz) 以内のキャリアだけを探索・復号する。
  最大 `passes` パス。`passes` 1 は `decode_block_cells` と同じメッセージを、精密化した位置で復号する (396 M 対 382 M)。復号は精密化した位置 (79 トーンのエネルギーの放物線) を報告する。**WSJT-X からの意図的な逸脱**
  (減算とパスは `ft8dec` のもの。LLR 以降の階段はライブラリのもの)。60 スロット、30 候補での測定: `jt9` のヒットは 1/2/3 パスで 1,001 / 1,192 / 1,206
  (`ft8dec`: 990 / 1,189 / 1,204)、ホストの命令数は 396 / 881 / 1,443 M (`ft8dec`: 335 / 850 / 1,278 M)。1 パス目より後のパスは、最大 `max_cand / 2` 個 (最低 8) の候補を、`ft8dec` の hard sync 下限 7 でデコードする (`ft8dec` は毎パス 300 個: そこからの逸脱)。`snr_db` は未検証、ノイズ専用スロットは未実施。
  参照一覧のどちらにもない新しい復号 9 件のうち 2 件はノイズのように読める (減算の幽霊は、どの SIC にもあるリスク)。
* `CellsWorker` / `CellTables` / `Grid` / `Found`、`HalfDbCells::{new, row_mut, mark_filled, filled_rows}`、`search_cells` / `merge_cells_parts` / `CellsPart` / `candidate_ready`、
  `engine::dsp::resample_to_8k` / `LinearResamplerI16To8k` (`fixed-point`、`Hz8000`。セル関連は、ファームウェアが `decode_block_cells` を組み立てる部品で、no_std + alloc) — **ワーカー**:
  `CellsWorker` は呼び出し側の作業ブロック・BP スクラッチ・テーブルを借りて 1 候補を復号する (`decode_candidate`: グリッド上の試行、続いて補間した位置での再試行)。
  `decode_block_cells` が候補ごとにすることと同じで、自前の `Box` / `Vec` はない (共有の LLR スクラッチ、最大 696 B は残る)。**変種 `d` はスコアが一定以上の候補だけ**: `with_d_min_score(CELLS_D_MIN_SCORE)` (16。実測値、Issue #765) は、探索スコアがそれ未満の候補に、グリッド上でも再試行でも staircase の最初の BP だけを走らせる (`CellsWorker::new` は staircase 全体を保つ。`decode_block_cells` と `decode_block_cells_sic` は 16 を設定する)。**走らせた BP の仕事量**: `bp_stats` / `take_bp_stats` が `fec::ldpc::bp::BpStats` (`calls`、`decoded`、`passes`: ワーカーのスクラッチで BP が回したメッセージ更新のパス数で、BP の時間はこれに比例する。`BpScratch::{stats, take_stats}` は任意のスクラッチについて同じものを返す。ホスト版の AP パスと OSD は数えない) を返す。**1 行ずつ書くストア**: `HalfDbCells::new` はゼロのストアを作り、
  `row_mut` / `mark_filled` で音声が届くたびに書く。探索は**書かれた行だけ**を読む (フィルより先の行は、スロットの終わりの先と同じく範囲外)。`search_cells` はキャリアの範囲を採点し、
  `merge_cells_parts` が各部分を `coarse_sync_gated_cells` の返す一覧に統合する。**どんな分割でもビット単位で同一** (2 コアで半分ずつ)。`candidate_ready` は、候補の復号が読む行がすべて書かれているかを返す
  (スロット末尾より前の emit の、早い / 遅いの振り分け)。**リサンプル**: `resample_to_8k` と `LinearResamplerI16To8k` は `src_rate` を 8 kHz にする。Kaiser 低域通過 (通過 3,200 Hz、阻止 4,000 Hz、40 dB。
  48 kHz で約 135 タップ、出力ごとに 1 回評価)。12 kHz の関数はサンプル単位で変わらない。測定: 22 録音を 12 → 48 → 8 kHz に通すと、15 / 30 候補で `jt9` の 402 件中 225 / 285 を復号する
  (それ以前の 12 → 8 kHz モデルは 226 / 286)。12 kHz からの `resample_to_8k` は、補間の代わりにポリフェーズ低域通過 (2 倍に上げ、60 dB、3 分の 1 に下げる) を使う。補間は各信号の像を
  `4 000 - f` に作っていた (2026-12-04 から。`docs/notes/FT8_REPLY_TIMELINE.md` の 8.8 節)。`LinearResamplerI16To8k` は今も補間する。48 kHz から (6 : 1) なら出力ごとに 1 サンプルを読むだけだが、12 kHz から (CoreS3 の UAC ストリーム) では像が残る。CoreS3 (`embedded-poc/m5stack-cores3-app`) と、測定として RP2350 (QEMU 上の Cortex-M33、`embedded-poc/rp2350-qemu`) で動いている。
* **プリセットと流れの残り** (`fixed-point` = `cells-flow` + `cells-ap`、`Hz8000`): `CellsOptions::{p0_window(), p1_window(), p1_late(), p2_late()}` (+ `with_max_cand`、`OsdOptions`、`SicOptions`) がプロファイルのプリセット
  (`docs/notes/PROFILES.md` §0: P0 は PSRAM のないボード、P1 は CoreS3、P2 は Pi Zero 2 W) で、**window path** `p0_window` (候補 30、BP の段階的な試行、後回しで上限 6 の OSD)、候補 24 の P1 の window、**late path** `p1_late` (window path に引き算 2 回。`p0_late` は非推奨になった旧名)、P2 のもの (3 回、OSD はその場で) です。`decode_block_cells_with(audio, Ft8Rate, &GatedSearch, &options)` は、スロットの音声に対して 1 回の呼び出しでどちらかを走らせます (ホスト向けの便利関数: 帯域全体のストアを作るので、マイコンのメモリの形ではありません)。
  ファームは部品を直接呼びます: `CellsProducer::{new, advance, finish, restart, store}` が音声の到着に合わせて行を作り、**`advance_window(&window, first)` / `finish_window` / `first_needed()` はスロットのスライディングウィンドウだけを受け取ります** (行のペアは 8 kHz で 3 200 サンプルを読み、
  ペアは順に進むので、呼び出し側は `first_needed()` より前を捨てられます。window path のピーク・ヒープは、最大 4 800 サンプルのウィンドウで 295 KB、スロット全体の 240 KB をセルと並べて持つと 514 KB です。どのブロック幅でも、スロット全体の
  セルとビット一致 (`tests/cells_producer.rs`))。`SnrBaseline::new(cells, tables)` は復号の SNR のための、スロットの雑音の基準で、**`SnrBaselineAccum::{new, add_rows, finish, reset}`** は行が書かれるたびにそれを足していきます (結果はビット一致。CoreS3 の、スロット終了後の 27 ms が、受信中に移ります)。
  呼び出し側のメモリの上での late path は、ファームが保持する `SicStorage` を使う `sic_passes_osd` (`ft8dec` の増分引き算、`ft8dec_sic`) です (音声の供給元はスロット全体を持つ必要があり、PSRAM のない RP2350 の late path は 520 KB に収まりません: 実測 624 KB)。`ApContext` は AP の段の QSO 文脈です(`cells-ap`)。
  数値とボードでの実行: `docs/notes/PROFILES.md` の section 0、`embedded-poc/rp2350-qemu/README.md`、`docs/notes/FT8_WINDOW_AND_COARSE_DESIGN.md` の section 36h。
* `osd_available()` — このビルドに FT8 の OSD フォールバックがあるか。`DecodeDepth::osd` と `Tuning::osd` が
  効くのはある場合だけ (`fft-rustfft`、なければ `osd` feature)。ない場合はエラーなしで無視されるので、OSD が必須の
  アプリはコンパイル時に assert する。

`GatedSearch`、`SpecFill`、`ReadCost` は `#[non_exhaustive]`: 構造体式ではなく `new` とビルダーメソッドで
作る。実験的なバンドベースバンド (`ft8::decode_block::band_bb`、音声 1 回読みとその上での減算) は公開 API ではなく、
`__internal::ft8_band_bb` (`internal-testing`)。

FT8 には `ft8::list_decode`（a7 / a8 リストデコーダ。全戦略の最後に走る —
[§3.4](#34-デコード戦略)）と `ft8::acquire`（`acquire_slot_phase`: 時計を
持たない受信機のための cold スロット位相取得。より長い録音から 5 s 間隔の
±2.5 s 窓 3 つを取り、`circular_dt_medoid` で 1 つにまとめる; #356）もある。

### FT4 cells フロー (`mfsk_core::ft4::cells`)

`fixed-point` + `ft8` + FFT バックエンドが必要 (FT8 cells の framer と demux、sc16 FFT を使う)。**マイコンのプロファイル (P0、P1) 向けのオプションで、WSJT-X
との相違** (`docs/notes/FT4_CELLS_DESIGN.md`、`PROFILES.md`): 候補は `getcandidates4` + `ft4_downsample` + `sync4d` ではなく、
half-dB の行スペクトルの 2 次元探索 (4 つの Costas ブロック、搬送波 x 開始行) から得る。各候補は音声の直接 DFT で精密化し、
シンボルスペクトルも直接 DFT で取る。その後はデコーダ自身のラダー (LLR、BP、OSD) で、SNR は本家と同じもの (復号した搬送波での
`getcandidates4.f90` のスコア)。候補ごとのベースバンドを賄えないボード向け。

* `decode_slot(audio_12k, &Ft4CellsOptions)` — 1 スロット全体 (サンプル 0 = スロット開始): ストア、探索、各候補、メッセージごとに
  1 復号。`snr_profile(audio)` はその SNR の元 (`engine::ft4_coarse::Ft4SnrProfile`。`ft4_coarse_sync_from_savg` がスコアを付ける
  のと同じもの)。
* `Ft4Cells` (ストア: 576 サンプルの 1152 点パワースペクトルを 288 サンプルごとに 1 行、104 Hz から 10.42 Hz のビン 285 個、各 1
  バイト)、`Ft4CellsProducer::{new, advance, finish, restart, store}` (音声が届くたびに行を作る。全スロットで作った行とビット単位
  で同一)、`ft4_gain_shift_for_peak`、`search(&Ft4Cells, n) -> Vec<Ft4CellsCand>` (`ready(filled)` は、候補をスロット終了前に
  復号できるか)、`Ft4CellsWorker::decode_candidate(audio, &cand, Option<&Ft4SnrProfile>)`、`refine`、`direct_cs`。
* `Ft4CellsOptions::p0()`: 30 候補、`nsync > 11` (本家経路のゲートは `> 8`。ここでは探索がスコアに関係なく上位を返すので、
  `> 8` ではノイズのみ 1 000 スロットで幻が 4 件出た)、開始位置と搬送波は同期シンボル 16 個の位相から精密化する (各シンボルを自身の
  トーン 1 本だけ DFT)。`#[non_exhaustive]`。
* 測定 (ホスト): WSJT-X の FT4 サンプルで `jt9` の 14 件中 9 件、幻なし、SNR は `jt9` と 0.6 dB 以内 (減算なし。本家経路は 3 ラウンド
  の減算で 14)。合成した混雑スロット 10 個で 150 局中 144 局。ノイズのみ 1 000 スロットで復号なし。**既知の損失**: 20 dB 強い局から
  100-200 Hz 離れた弱い局 (設計ノート §7)。
* **8 kHz** (もう一つの相違: WSJT-X は 12 kHz だけを読む): `Ft4Rate::{Hz12000, Hz8000}`。`decode_slot_at(audio, rate, &opts)`、
  `Ft4CellsProducer::new_at(rate, ..)`、`Ft4Cells::new_at`、`snr_profile_at` (取り込み中は `Ft4SavgBuilder::with_nsps(rate.nsps(), ..)`)、
  `Ft4CellsOptions::p0_for(rate)` (8 kHz では `nsync > 11`)。ストアの格子は両レートで同じ (24 ms ごとの行、10.42 Hz のビン)。8 kHz
  の行変換は 768 点 (`engine::dsp::fft_mixed_768_sc16`、利得は 1152 点と同じ 1/128)、SNR のピリオドグラムは 1 536 点の f32 FFT。`fft-extern` のボードは両方を用意する (どちらも 2 の冪でなく、ESP のプランナーはどちらも持たない。`engine::fft::BuiltinPlanner` / `BuiltinPlanner16` は両方を持つ)。候補は
  ストアのレートを持つ (`Ft4CellsCand::rate`)。`Ft4CellsWorker::decode_candidate_from(&mut A, ..)` はスロットを `Ft4Audio` 経由で
  1 シンボルずつ読む (候補 1 つで 119 回) ので、受信機はスロットをデコーダのメモリの外 (SD、SDRAM) に置ける。ホスト: WSJT-X の
  サンプルを 8 kHz に変換したもので `jt9` の 14 件中 10 件、幻なし。ノイズのみ 1 000 スロットで復号なし、10 000 スロットでは通常 0 件、自局の AP で 2 件 (12 kHz は 1 件)。ストリーミングでヒープの
  ピーク 161 kB (`docs/notes/ICAP_FIT.md`)。減算は 12 kHz のみ。
* AP: `Ft4CellsWorker::set_ap(Option<&ApHint>)` (`clear_ap` で無効、既定は無効): 本家の受信側の仮説をラダーの最後の段で試す。
  仮説はブラインドの `CQ ??? ???` と、ヒントのコールがあれば `MyCall ??? ???`。unpack できない復号は捨てる
  (`ft4_decode.f90:447-448`)。ホスト: 1 局の閾値が 0.25-0.43 dB 下がり、他局どうしの交信とノイズでは余計な復号なし。
* 2 パス目のための減算 (`decode_slot` は使わない): `subtract_fixed_blocks(audio, &result, &mut FixedTables, block_syms)`
  (固定小数点、`block_syms` シンボルごとに複素振幅 1 つ。測定は 4) と、浮動小数点版の `subtract_cheap_blocks` (`GfskPulse` と
  使う)。フレーム全体で振幅 1 つ (`block_syms = usize::MAX`、`ft4::subtract::subtract_signal` と同じ) では、搬送波が 0.5 Hz ずれる
  とほとんど何も引けない。CoreS3 の受信機 (`ft4-cells-flow`) は再生したサンプルで 14 件を復号し、減算は切ってある: 1 局 50 ms
  では応答の予算に収まらなかった (設計ノート §14-18)。

---

## 7. Feature フラグ

**正本は `mfsk-core/Cargo.toml` の表**であり、ドキュメントとして読む
価値がある — 各フラグにそれを選ばせた実測が併記されている。ここでは
Rust ホスト消費者に関係する分だけをまとめる。`no_std` と固定小数点側は
[`EMBEDDED.md`](EMBEDDED.ja.md)。

`default = ["std", "ft8", "ft4", "parallel", "fft-rustfft"]`。

| Feature | 既定 | 効果 |
|---|---|---|
| `std` | on | 標準ライブラリ。off にすると `alloc` と extern FFT バックエンドが要る |
| `alloc` | — | アロケータ付き `no_std` |
| `ft8` | on | FT8 の ZST・decode・wave_gen |
| `ft4` | on | FT4 の ZST・decode |
| `fst4w` | off | FST4W-120/300/900/1800 の ZST、`Fst4wMessage`、`Ldpc240_74`、decode。`fst4` を含意し、`full` に入る。feature matrix の行は `fst4w` と `alloc fst4w fft-extern` |
| `fst4` | off | FST4-15/30/60A/120/300/900/1800 の ZST・decode。**ホスト専用ではない** — backend 非依存の engine を完全に通り、`alloc,fst4,fft-extern` で型検査が通る（issue #306） |
| `wspr` | off | WSPR の ZST・decode・synth・スペクトログラム探索 |
| `jt9` / `jt65` / `q65` | off | **#390 以降ホスト専用ではない** — バックエンドを強制せず、`alloc,<mode>,fft-extern` で `std`/`rustfft` を一切引かずに型検査が通る（`ci.yml` がビルドする `scripts/feature-matrix.txt` の feature matrix に 1 行ずつ）。デコーダのみで、組込アプリからの利用はまだ無い |
| `msk144` | off | MSK144 — `Protocol` の ZST は無く、独自のトップレベルドライバを持つ |
| `jtty` | off | JTTY — `Protocol` の ZST は無い。FFT を使わないモジュール（`source`・`crc`・`tbcc`・`tx`・`pack`・`trellis`・`correlate`・`ladder`・`subtract`）はどこでもビルドでき、`dsp`・`rx`・`assemble` はホスト FFT（`fft-rustfft` か `fft-extern`）が要る。feature matrix に `alloc,jtty` と `alloc,jtty,fft-extern` の行がある |
| `uvpacket` | off | 非 WSJT の応用例、4 サブモード ZST。`fst4` を引き、かつ **`std` を明示的に宣言する**（`std::f32::consts::PI` を使うため） |
| `packet-bytes` | off | `PacketBytesMessage` — バイトペイロードの `MessageCodec` 例 |
| `full` | off | 全プロトコル + `uvpacket` + `packet-bytes` + `serde` + `parallel` + ホスト FFT |
| `parallel` | on | パイプラインでの rayon `par_iter`（wasm では no-op） |
| `fft-rustfft` | on | ホストの FFT バックエンド |
| `fft-extern` | off | 最終バイナリが `mfsk_core_make_default_fft_planner` を供給する。`engine::fft` 参照。FFT ライブラリが無ければ `engine::fft::BuiltinPlanner` / `BuiltinPlanner16`（pure Rust）を返せる。対応するのは cells flow の長さだけで、忠実パイプライン（FT8 のダウンサンプル、WSPR、MSK144、JT9）の長さは扱わない |
| `dotprod-extern` | off | 同様に `mfsk_core_dotprod_f32` |
| `fixed-point` | off | **cells flow** (= `cells-flow` + `cells-ap`、2026-12-01 以降。`cells-ap` は 2026-12-03 に分離): FT8 / FT4 を 8 kHz で、半 dB のセルからデコードする。それが読む整数フロントエンドを含む。**加法的**: `full,fixed-point` は `full` のすべての関数と結果を保つ。以前は組込の数値パス(`u16` のスペクトログラム)だった。それは今は `old-s3-flow` |
| `cells-flow` | off | QSO 文脈の AP の段を除いた cells flow(AP を使わないイメージが指定する名前。例: ICAP のアプリ)。加法的 |
| `cells-ap` | off | FT8 cells flow の QSO 文脈の AP の段(`ApContext`、`CellsWorker::with_ap_context` / `set_ap_context` / `decode_partner`。2026-12-03 以降)。`cells-flow` を含意し、`fixed-point` がこれを含意する。これがないとそれらの項目は存在しない(黙って何もしないのではなくコンパイルエラー)。文脈を設定しない worker のデコードはどちらでも同じ |
| `old-s3-flow` | off | **非推奨**(旧 S3 フローとともに削除、`docs/notes/PROFILES.md` section 9): 旧 S3 フローの `u16` スペクトログラム、`i16` DFT、スライディング和。8 kHz では `coarse_sync_gated` / `decode_block_low_mem` / Goertzel の窓と探索も別になる。**加法的ではない**。`nstep-half` と `cells-flow` を含意する。ボードは `fixed-point` と並べて指定する |
| `serde` | off | 公開結果型への `Serialize`/`Deserialize` |
| `instrument` | off | `wspr::instrument` と `fec::conv::fano::instrument` のプロセスグローバルな 22 個のカウンタ。組込の WSPR ベンチマークと 2 つのテストが読む。`full` には含まれない |
| `internal-testing` | off | `mfsk_core::__internal` を足し、クレート自身のテストと組込みビルド向けに crate 非公開の engine 内部を再エクスポートする（semver の約束は無い）。それ以外は何も変わらず、他のパスは有無にかかわらず同じ。意図的に `full` に**含まれない** |

嵌まりやすいフラグ:

- **クレート全体を対象とするコマンドでは `internal-testing` は必須。**
  無いと `cargo clippy --all-targets --features full` が `fst4_wsjtx_samples` など `__internal` を呼ぶテストで `E0603`（private item）を報告する。
  これはフラグ不足であって、あなたが壊した回帰ではない。
- **`old-s3-flow` は `nstep-half` を含意する**(2026-12-01 までは `fixed-point`)。 切り離すと、ホストの
  固定小数点が組込（NSPS/2）とは違う時間グリッド（NSTEP=NSPS/4）で走り、
  同じ WAV に対して候補の順位が全く変わってしまった — `qso3_busy` の
  単一パスで 4 対 7 decode。ホスト固定小数点の存在意義は組込を忠実に
  模擬することである。
- **`wspr-ddc` と `wspr-ddc-cascade` は排他**である（`decode_scan_inner`
  の `compile_error!`）。WSPR のチャネライザを参照実装の全スロット FFT から
  ストリーミングダウンコンバータ（単段 / 2 段カスケード）へ差し替える。
  ホストの既定は厳密な参照実装のまま。
- **`wspr-fano-cap-fast` は上げ放題のノブではない。** サイクル予算を
  参照実装より上げ始めると phantom decode を作り出す。掃引した表は
  `wspr::decode` にある。

---

## 8. ランタイムレジストリと trait 面の検証

### 8.1 `PROTOCOLS` レジストリ

`mfsk_core::PROTOCOLS` は `&'static [ProtocolMeta]` で、各
`Protocol` 実装 ZST の関連定数からコンパイル時に組み立てられる。
「このビルドは何をサポートするか」を尋ねる消費側は、自前のリストを
ハードコードする必要が無い:

```rust
use mfsk_core::PROTOCOLS;

for p in PROTOCOLS {
    println!(
        "{:10}  {:>3}-tone  {:>4} bits/sym  {:>5.1} s slot  ID={:?}",
        p.name, p.ntones, p.bits_per_symbol, p.t_slot_s, p.id,
    );
}
```

各 `ProtocolMeta` は protocol の `id` (`ProtocolId`、
ファミリレベル)、表示名 `name`、および trait 面が公開する全定数を
保持する — 変調 (`ntones`, `bits_per_symbol`, `nsps`, `symbol_dt`,
`tone_spacing_hz`, `gfsk_bt`, `gfsk_hmod`)、フレーム (`n_data`,
`n_sync`, `n_symbols`, `t_slot_s`)、コーデック (`fec_k`, `fec_n`,
`payload_bits`)。この幾何情報に加えて、ホストが他に尋ねる手段の無いものを公開する:

* `tx_start_offset_s` — スロットの先頭から、DT = 0 のフレームの最初のトーンまでの秒数で、
  `dt_sec` を測る基準。FT8、FT4、FST4-15、Q65 の 15 / 30 s で 0.5、他の FST4
  サブモード、Q65 の 60 s 以上、WSPR、JT9、JT65 で 1.0（Q65 は `q65.f90:130-131` と同じく
  `nsps` に従う。#399 まではどのサブモードも 1.0 を公開していた。JT9 と JT65 は #726 まで 0.0）。
* `tx_buffer_start_samples_12k` — 合成したバッファの置き場所。スロット先頭からのサンプル数で、
  WSJT-X の送信機が出し始める位置（`delay_ms`）。FT4 は 3600、FT8 は 6000、1 秒のモードは 12 000。
  送信はこれで置き、`tx_start_offset_s` では置かない。FT4 以外ではフレームは DT = 0 に来る。
* `slot_samples_12k` — サンプル数で表したスロット（FT4 90 000、FT8 180 000、
  FST4-300 3 600 000）と、`decode_fft1_size` — デコーダがスロット全体に
  かける前方 FFT（`Protocol::DECODE_FFT1_SIZE`。FT4 92 160、FT8 192 000、
  **FST4-300 4 194 304**、**FST4W-1800 21 591 360**（最大）、独自のフロントエンドを持つモードは 0）。後者は、
  「どのモードでも呼び出しの形は 1 つ」がメモリの話としては間違いになる数字である。
* `profile: DecodeProfile { caps, sync_scale }`。

`caps` は `registry::caps` のビットからなる `u32` で、どのビットも公開 API の
操作を名指す。`tests/registry_caps.rs` が `AnyDecoder` と突き合わせ、さらに
デコーダが渡すエンジン trait と双方向に突き合わせている（trait が無いのに
ビットを主張すれば失敗し、ビットが無いのに trait があっても失敗する）:
`WSJT77_FAMILY` 0（FT8 / FT4 / FST4 のデコーダ。`Extras` の `ap_hint`・`eq`・
`filter` と、`DecodeParams` の局情報と QSO 文脈から組み立てる QSO 文脈 AP の段。
Q65 と JT65 もそれらのフィールドを読むが、このビットは持たない。`DECODE_HANDLE`
は非推奨の別名）、`SNIPER` 1、
`AP_NARROW` 2、`AP_WIDEBAND` 3、`SIC_ROUNDS` 4、`SIC_EARLY` 5、`OSD` 6、
`EQ_MODE` 7、`STRICTNESS` 8、`BUDGET` 9、`ON_RESULT` 13、`ENCODE` 14、
`NOISE_BLANKER` 16（FST4 の全サブモード）、`TX_FREQ` 17（FT8。マーカ trait が
無いので主張リストが固定する）、`DECODER` 18（`AnyDecoder` がそのモードを開く:
全 `Mode`）。ビット 10-12 は 0.15.0 で退役し、再利用しない（#698）。0.12 の
ビルダーの `.known()` と `.fft_cache()` を表していた。**ビット 15 は意図的に飛ばしてある**: これは
`MFSK_CAP_STREAM_RECEIVER` で、`mfsk-ffi` だけが定義する（JTTY にはそれを
主張するレジストリ entry が無い）。
`sync_scale` は、呼び出し側が設定する同期閾値（`Tuning::sync_min`、
`SearchTuning::score_threshold`）の読み方を示す。スケールは同じ数値ではないからだ:
`CostasAbsolute`（FT8。雑音に固定値は無い）、`BaselineNormalised`
（FT4、および #554 以降の FST4: スペクトルをフィットしたベースラインで割るので、
雑音は ~1.0 にあり、それ未満の閾値はあらゆるピークを通す）、`SyncFraction`（WSPR、JT9、JT65、
Q65: sync の電力を sync と雑音の和で割った 0‥1 の値で、既定は
`DEFAULT_SCORE_THRESHOLD` = 0.1）。

レジストリは**既定の探索パラメータを持たない**（#698: `DecodeDefaults` と
`sniper_max_cand_cap` は 0.15.0 で無くなった。読んでいたのは `default_params` の帯域だけ）。
モードの既定値は `decoder::default_params(mode)` で、すべてのデコーダ、
`AnyDecoder::with_defaults`、C の `mfsk_params_init` がここから始まる。FT 系では同期閾値と
候補数をその `Depth` が決める（[§2.2](#22-decodeparams-と-depth)）。設定される帯域:

| モード | 帯域 (Hz) | 出所 |
|---|---|---|
| FT8、FT4 | 200-4000 | `jt9` のコマンドライン（`jt9.f90:40-41`） |
| FST4（7 つすべて） | 600-1400 | GUI の F Low / F High（`mainwindow_settings.cpp:481-482`） |
| FST4W（4 つすべて） | 1400-1600 | `jt9 -W` の `-f 1500 -F 100` |
| WSPR | 1400-1600 | `wspr::search::default_search_params()` |
| JT9 | 200-4000 | `jt9::search::default_search_params()` |
| JT65 | 1000-2000 | `jt65::search::default_search_params()` |
| Q65（10 個すべて） | 200-3000 | `q65::search::default_search_params()` |

スキャン系モードの時間窓・スコア閾値・候補数の上限も、各自の `default_search_params()`
から始まる。

ルックアップ:

* `by_id(ProtocolId::Q65)` — ファミリ id を共有する*すべての* entry。
  Q65 は 10 件、FST4 は 5 件、その他は 1 件。
* `by_name("Q65-60D")` — 名前の厳密一致検索。
* `for_protocol_id(id)` — 同じ id を共有する最初の entry。
  「ファミリ毎に 1 mode」のケースで便利。

family / sub-mode の区別が最も効くのは Q65 である: 10 sub-mode すべてが
`ProtocolId::Q65` を共有しつつ、NSPS・トーン間隔・スロット長が異なる
ため、別々の registry entry として存在する。

レジストリ本体は `mfsk-core/src/registry.rs` 内部の
`protocol_meta!` マクロで構築される。新しいプロトコルの追加は
ZST + 表示名で 1 行ずつ。

### 8.2 汎用 trait 面検査

`tests/protocol_invariants.rs` は 1 つの汎用
`assert_protocol_invariants::<P>` を配線済みの全 ZST に対して実行する —
30 個: WSJT 系 26 に加えて `uvpacket` の 4 つ — そして ~25 個の trait レベルの
不変条件を pin する。その中に `FecCodec::N ≤ N_DATA × BITS_PER_SYMBOL` と
`GRAY_MAP` の長さの契約 `[2^BITS_PER_SYMBOL, NTONES]` がある。

新しいプロトコルはここに 1 行を得る。MSK144 と JTTY は現れない。どちらも
`Protocol` を実装しないからで、これは設計上の決定であって、埋めるべき穴では
ない。

---

## ライセンス

リポジトリルートの [`LICENSE`](../../LICENSE) を参照。ここにある
アルゴリズムはすべて WSJT-X（Joe Taylor K1JT ら）に由来し、各ソース
ファイルが移植元の `lib/*.f90` / `lib/*.c` を明記している。
