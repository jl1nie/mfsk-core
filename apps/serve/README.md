# mfsk-serve

A resident process that decodes and encodes through `mfsk-core`: JSON lines on stdin, JSON lines on stdout. One decoder per mode is kept between
requests, so the callsign hash table, the latest periods and a period's checkpoint state live as long as the process does.

```sh
cargo install --git https://github.com/jl1nie/mfsk-core --rev <commit> --profile dist mfsk-serve
echo '{"op":"decode","id":1,"mode":"FT8","wav":"slot.wav","depth":"normal"}' | mfsk-serve
mfsk-serve bench slot.wav        # time the decoder per depth, cold and warm, and at the checkpoints
```

The protocol, the checkpoints, the encode request, and how to read `bench` on a board are in the manual:
[`docs/reference/MANUAL_SERVE.md`](../../docs/reference/MANUAL_SERVE.md) (日本語: [`MANUAL_SERVE.ja.md`](../../docs/reference/MANUAL_SERVE.ja.md)).

Three lanes (`batch`, `slot`, `tx`) run at once, and the slot steps and the reply's waveform stream are in the manual (§4).

A host program, not `no_std` (`std`, `serde_json`, `rayon`): a microcontroller's firmware calls the library's cells-flow pieces itself (see the manual); `--flow window|late` is for a small Linux board.

A sample app: `publish = false`, no tag, no network, no support promise. Tests: `cargo test -p mfsk-serve --release`.
