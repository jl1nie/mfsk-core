# mfsk-serve — マニュアル

`mfsk-core` でデコードとエンコードを行う常駐プロセスです。stdin に 1 行 1 JSON を渡すと、リクエストごとに 1 行以上の JSON が stdout に返ります。

> **サンプルアプリです。** `publish = false` で、独自のタグはありません。他の言語のプログラムから、スロットをまたいでデコーダを保持する使い方を示すために書かれました。
> 読み書きするのはファイルと stdin/stdout だけで、ネットワークも認証もありません。
>
> **ホスト向けのプログラムで、`no_std` ではありません。** `std`(ファイル、時計、`catch_unwind`)と `serde_json`、`rayon` を使います。マイコンでは動かしません。マイコンのファームは、ライブラリのセルの流れの部品(`CellsProducer`、`search_cells`、`CellsWorker`、`sic_passes_osd`)を、自分のメモリの上で直接呼びます(`embedded-poc/rp2350-qemu` と CoreS3 のアプリがその例)。ここの `flow` は、小型の Linux ボード(`docs/notes/PROFILES.md` のクラス 2)のためのものです。

## 1. なぜ常駐プロセスか

1 スロットずつデコードするプログラムは、スロットごとにプロセスを起動するか、1 つを保持するかを選べます。`Decoder` は呼び出しの間に状態を持ちます:
コールサインのハッシュ表、直近 2 周期(FT8 a7)、周期内のチェックポイント状態です。スロットごとにプロセスを起動すると、毎スロットこれらが空から始まり、
1 スロット前に全文で聞いたコールサインも `<...>` と表示されます。このプロセスは、動いている間、モードごとに 1 つのデコーダを保持します。

これだけで速くなるわけではありません。x86 での実測(`qso3_busy.wav`、1 スレッド)では、ウォームなプロセスが節約するのは、82〜620 ms の呼び出しのうち 10〜21 ms です
(`Depth::Fast` 82 ms、`Normal` 280 ms、`Deep` 620 ms)。ボード上のコストは [#761](https://github.com/jl1nie/mfsk-core/issues/761) の課題で、`bench`(5 節)で測ります。

## 2. インストール

```sh
cargo install --git https://github.com/jl1nie/mfsk-core --rev <commit> --profile dist mfsk-serve
```

`--profile dist` は、fat LTO・コード生成単位 1 のリリースビルドです。Apple の arm64 コアで測ると、どの depth でも 3.6〜5 % 速く、出力は同じで、ビルドは遅くなります(そのマシンで 50 秒、通常は 14 秒)。Raspberry Pi では測っていません。fat LTO のリンクはメモリと時間を多く使うので、1 GB のボードでは終わらないことがあります。失敗したら `--profile dist` を付けずに(通常の `release` プロファイルで)インストールしてください。

`--rev` でビルドを固定します。指定しないと `main` の先端がビルドされ、まだリリースに入っていない変更を含むことがあります。Raspberry Pi では、64 ビット OS を使い、
ボード上でビルドしてください。32 ビット ARM では、rustc 1.100.0 は NEON を不安定なターゲット機能としてしか提供しません(将来エラーになるという警告が出ます)。
`RUSTFLAGS="-C target-cpu=native"` は使えますが、その効果は測っていません。

## 3. コマンド

```text
mfsk-serve                                    stdin が閉じるまでリクエストを処理する
mfsk-serve decode FILE [--mode M] [--depth D] [--band LO-HI] [--flow F]    1 リクエストを処理し、stdout に答える
mfsk-serve bench FILE [--mode M] [--iters N]                    FILE でデコーダの時間を測る
```

どのコマンドも `--threads N`（または環境変数 `MFSK_SERVE_THREADS=N`）で、デコーダのワーカースレッド数に上限をかけられます。`0` または省略なら rayon の既定（全コア、または `RAYON_NUM_THREADS`）のままです。無線機の制御など他のプロセスが同じボードで動くときは指定してください。デコーダは候補ごとの並列処理と `refine_dt` の 3 回の試行で他のコアを使いますが、`--threads 1` なら 1 コアに収まります（出力は同じで、時間だけが変わります）。

`FILE` は `.wav`(モノラル、12 kHz、s16 または f32)か `.raw`(s16le、モノラル、12 kHz)です。`M` はライブラリでの綴りのモード名(`FT8`、`FT4`、
`FST4-60`、`WSPR` など)で、既定は `FT8` です。

## 4. プロトコル

どの行も 1 つの JSON オブジェクトです。リクエストは `op` を持ち、`id` を持つことができます。それに答える行はすべて同じ `id`(任意の JSON 値、または無し)を持ちます。
リクエストは 1 つずつ順に処理されます。処理できない行には `error` が 1 行返り、次のリクエストは通常どおり処理されます。

### `decode`

| フィールド | | |
|---|---|---|
| `mode` | 必須 | モード名 |
| `wav` | 必須 | パス。`.raw` は s16le として、それ以外は WAV として読む |
| `depth` | | `fast`、`normal`、`deep`(無ければライブラリの既定の `deep`) |
| `band` | | `[lo, hi]`(Hz)(無ければそのモードの既定の帯域) |
| `period` | | UTC グリッド上の周期の番号。`prefix` に必要で、周期をまたぐ状態は、これが与えられたときだけ使われる |
| `budget_ms` | | この時間(ミリ秒)が過ぎたら、候補を取るのをやめる |
| `learn` | | デコードの前に `learn_callsign` に渡すコールサイン |
| `prefix` | | `true`: 呼び出しは `Decoder::decode_prefix`、`wav` はそれまでの周期。`period` が必要 |
| `samples` | | ファイルの先頭からこのサンプル数だけを使う。録音全体をチェックポイントごとに再生できる |
| `flow` | | FT8 のみ。`faithful`(既定: `Decoder<Ft8>`、WSJT-X の流れ。`depth` で労力を決める)、または、8 kHz に変換したスロットへの、セルの流れのマイコン向けプリセット 2 種 (P0 の window path、P1 の late path): `window`(候補 30、BP の段階的な試行、上限 6 の OSD。ボードがスロットの境界の前に出せる分)と `late`(同じ流れに、引き算を 2 回加える。復号が増え、ホストで `window` の約 1.5 倍の手間)。これらが受け付けるのは `band` だけで、忠実版の呼び出しの `depth`、`prefix`、`budget_ms`、`learn`、`period` は断られる。ハッシュ化されたコールサインは `<...>` と表示される(ハッシュ表がない)。`done` の行には `flow` が付き、`candidates` と `budget` は付かない |

同梱の `qso3_busy` のスロット(ホスト、1 スレッド)では、`faithful` が 21 件で 0.75 秒、`late` が 13 件で 56 ms、`window` が 11 件で 36 ms。セルの流れの 2 つのメッセージは、いずれも忠実版の呼び出しの部分集合です。この流れは、スロットの中で返答しなければならない、小型の Linux ボードのためのものです(`docs/notes/PROFILES.md`)。

depth、帯域などの設定はこのリクエストのものです。省略したリクエストは、前のリクエストの値ではなく既定値になります。

応答: デコードしたメッセージごとに `row` が 1 行、最後に `done` が 1 行です。

```json
{"id":7,"type":"row","mode":"FT8","text":"CQ EA2BFM IN83","freq_hz":2279.75,"dt_sec":0.105,"snr_db":-16.5}
{"id":7,"type":"done","rows":21,"candidates":161,"elapsed_ms":312.9,
 "budget":{"exhausted":false,"candidates_skipped":0,"stages_run":643,"cut_at_sync":null}}
```

`candidates` は、その呼び出しの最初の探索が残した候補の数です(`SlotResult::candidates`。探索した数であり、再現率の指標ではありません)。`budget` はライブラリの
`BudgetReport` です。`elapsed_ms` は壁時計の時間で、人が読むためのものです。

**チェックポイント。** `prefix` を付けると、チェックポイントより前の呼び出しは行を返しません。FT8 のチェックポイントは 141 696、162 432、180 000 サンプルで、
デコーダが自分の一覧を持っています(`AnyDecoder::prefix_points`)。全長での呼び出しは、その周期の完全な集合、つまり周期全体を 1 回で処理した呼び出しと同じ行を、
同じ順序で返します。同じ周期の前の呼び出しで見つかった行も、もう一度含まれます。

### `encode`

| フィールド | | |
|---|---|---|
| `mode`、`text` | 必須 | メッセージ |
| `f0_hz` | 必須 | キャリア: トーン 0 の周波数 |
| `rate` | 必須 | サンプルレート。1〜192 000 Hz |
| `out` | 必須 | パス。s16le の生サンプルがここに書かれる |
| `amplitude` | | s16 波形のピーク(無ければ 14 000) |

```json
{"id":"tx","type":"encoded","mode":"FT8","text":"CQ JA1ABC PM95","hashed_calls":["JA1ABC"],"samples":606720,"out":"/tmp/tx.raw"}
```

`text` は、受信側が表示するとおりのメッセージです。波形は 0 サンプル目から始まる 1 フレームで、周期の中に置く(FT8 では境界の 0.5 秒後)のは呼び出し側の仕事です。
`hashed_calls` は、メッセージがハッシュとして送るコールサインです。プロセスはこれを自分のデコーダに渡す(`learn_callsign`、WSJT-X の `record_tx_hashes`)ので、
それを指す返信が解決されます。

### `error`

```json
{"id":4,"type":"error","error":"unknown depth \"warp\" (fast, normal, deep)"}
```

JSON でない行には `id` がありません。ライブラリの中で panic したリクエストには `error` が返り、そのモードのデコーダは破棄されます(次のリクエストで空のまま作り直されます)。
panic の後は状態が分からないためです。

### スロットの各段、送信ストリーム、レーン

`mfsk-serve` は 3 つの**レーン**を同時に動かします。`batch`（`decode`、`encode`、`resample`）、`slot`、`tx` です。リクエストは同じレーンのリクエストの後ろでだけ待ち、1 つの応答の行はまとめて書かれ、別レーンの応答は終わった順に届くので、`id` で対応づけます（`mfsk-serve decode` が使う `Server::handle` は 1 レーン形です）。Pi Zero 2 W（1 コア）で、`slot_emit`（約 270 ms）と `slot_sic`（約 350 ms）の最中も、20 ms ごとの `tx_read` の遅れは 10 ms 以内でした。1 レーンでは最大 549 ms 遅れました。

| op | リクエスト | 応答 |
|---|---|---|
| `slot_open` | `peak`（i16 の値。cells のゲインシフト）、`mode`、`qso`（FT8: 運用者の QSO、下記）、`ap`（FT8: 盲目 CQ の AP ステップ、既定 false） | `done` |
| `slot_feed` | `samples`（8 kHz モノ s16le、base64） | `done`（`filled_rows`） |
| `slot_emit` | | `row`（`"where":"emit"`）、`done`。174 行が揃う前は error |
| `slot_sic` | `staged`（既定 true: emit があればそのデコードから始める） | `row`（`"sic"`、`"ap"`）、`done`（`partner`） |
| `slot_finish` | | `row`（`"tail"`）、`done` |
| `tx_open` | `text`、`mode`、`f0_hz`、`amplitude`、`rate`（既定 48000） | `tx`（`samples`、`open_ms`） |
| `tx_read` | `n` サンプル | `audio`（`data` は base64 s16le、`remaining`） |
| `resample` | `wav`（12 kHz）、`out`（8 kHz s16le の raw） | `resampled`（`samples`、`peak`） |

`slot_open` と `tx_open` の `mode`（`FT8`（既定）または `FT4`）。FT4: 7.5 s のスロット、8 kHz の cells フロー。`slot_emit` は行が揃った候補をデコードします。`slot_sic` はそこまでにデコードした信号を音声から引き（1 シンボルに 1 つの振幅で、シンボルの中心の間は線形に補間します。+10 dB 以上のデコードは先にフレームの開始位置を詰めるので、強い局の下にある弱い局が見つかります: 24 節）、残りをもう一度探索します（`staged` は意味を持たず、常にそこまでのデコードから始めます）。`slot_finish` が残りをデコードし、`slot_sic` の後ならもう 1 回同じパスを行います。`ft4_mult` の n30（10 スロット、各 30 局）を Pi Zero 2 W で実時間に流すと、SIC のステップなしで 126 件、**ありで 196 件**で、スロットに無いメッセージはありませんでした。`slot_sic` は 173 ms、`slot_finish` は 192 ms（中央値）で、最後のデコードはスロットの終わりの 1.12 秒前でした（`docs/notes/FT4_CELLS_DESIGN.md` の 23 節）。返信の波形は FT8 と形式が違いますが、FT8 と同じく少しずつ生成されます。スロットの時計は呼び出し側が持ちます。ドライバ: `apps/serve/examples/slot_driver.py`、`tx_stream_test.py`。

FT8 の `slot_sic` は、スロット全体での減算を 3 パス行います（3 パス目は最大 8 候補）。`slot_emit` を呼ばずに 13.4 s で呼ぶと（`slot_driver.py` の既定。`--staged` は 14.1 s に emit、14.2 s に SIC）、実録音 60 スロットで `jt9` の 1 458 件中 1 279 件（87.7 %、ホストのモデル）、Pi Zero 2 W のライブ IQ（7041 kHz、混雑時）では `slot_sic` は中央値 0.77 s、最悪 14.30 s に終わりました（`docs/notes/FT8_REPLY_TIMELINE.md` の 8.10 節）。13.6 s では、同じスロットを Pi で実時間に流して 1 284 件（88.1 %）、それ以外のメッセージは 20 件、最後のデコードはスロットの終わりの 664 ms 前（中央値）でした。staged では 1 290 件と 23 件、最後のデコードは終わりの 109 ms 前でした（8.9 節）。

**相手の応答の AP（FT8）。** `slot_open` の `qso` は `{"mycall", "call", "stage", "freq_hz", "dt_sec"}` です。運用者と相手のコール（どちらも標準のコール。ハッシュや複合のコールは固定するビットが無いので拒否します）、相手が次に送るはずのもの（`replying`: レポートかグリッド、`rogers`: `RRR`、`RR73`、`73`、`signoff`）、相手を最後に聞いた位置（デコードの `freq_hz` と `dt_sec`）です。そのスロットでは、相手の近くの候補が毎ラウンド AP のパスを受け、`slot_sic` と `slot_finish` の後に相手自身の候補を AP つきでデコードします（行は `"ap"`。`done` の `partner` はそのパスがデコードした数で、既に返したものも含みます）。実録音 60 スロットに応答を足したもの（`ap_busy_cells`、この SIC）で、`RR73` は -22 dB で AP なし 53 %、あり 79 %、`-15` は 48 % と 69 %、最も強い局から 25 Hz では AP なし 0〜6 %、あり 4〜19 % でした。誤受理は各段階 180 スロットで 0 件、パスのコストは中央値で SIC の 0.1 % です（`docs/notes/FT8_REPLY_TIMELINE.md` の 8.10 節）。`ap`（階段が失敗したすべての候補への盲目 CQ の AP ステップ）は既定で無効です。Pi では、混んだ 11 スロットで SIC を 0.77 → 1.20 s にして、増えたのは 1 件でした。

## 5. ボードで測る

```sh
mfsk-serve bench qso3_busy.wav --iters 6
```

depth ごとに、`whole #i` は周期全体の呼び出しで、`#0` がコールド(プロセスの最初の呼び出しで、スロットごとにプロセスを起動する場合に毎スロット払うもの)です。
続く `prefix period i` は、同じ周期をデコーダのチェックポイントごとに 1 回ずつ流し込んだものです。数値は、実行したマシンの壁時計の時間です。

返信に必要なのは、周期が終わってからの時間です。返信の期限は送信音声の開始で、FT8 では境界の 0.5 秒後です。`decode_prefix` では、その行の最後の数値が該当します。
`Fast` で周期全体を 1 回で処理する場合は、その全体です。ボード上で実行して、これを 0.5 秒と比べてください。呼び出しの時間が段階ごとにどこへ行くか、その読み方は [`docs/notes/FT8_SLOT_PROFILE.md`](../notes/FT8_SLOT_PROFILE.md) にあります。それより前のチェックポイントには、次のチェックポイントまでの時間があります
(FT8 では A から B まで 1.7 秒、B から終了まで 1.5 秒)。

## 6. 制限

- 12 kHz の音声のみです。別のレートのファイルは、リサンプルされずに拒否されます。
- 同時に処理するリクエストは 1 つです。デコーダはプロセス間で共有されません。独立した 2 つのストリームが必要なら、プロセスを 2 つ起動してください。
- `period` は呼び出し側が言ったとおりに扱われます。このプロセスは時計を持ちません。
