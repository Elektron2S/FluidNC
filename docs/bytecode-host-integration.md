# Host integration: FluidFire (Elektron2S/inkscape-fluidnc-laser)

What the host needs to change to send jobs as FluidNC Laser Bytecode (FLB,
see [bytecode-protocol.md](bytecode-protocol.md)). Based on the host repo's
`main` branch as of 2026-12-13 (`src/device.rs`, `src/gcode.rs`, `src/app.rs`,
`src/model.rs`, `src/machine.rs`). The reference encoder to port is
`tools/flb_encode.py` in this repo; its `--example` output is the test vector set.

Because an FLB frame is just a line answered by `ok`/`error:N`, the device
thread, status parsing, stop/feed-hold, SD upload and progress logic all stay
as they are. The work is almost entirely in job generation.

## 1. New module `src/flb.rs` (encoder)

Port `tools/flb_encode.py`:

- `crc16(&[u8]) -> u16` (CCITT-FALSE), `varint(u32)`, `zigzag(i32)`.
- Op builders: `feed`, `power`, `rapid_rel`, `line_rel`, `line_rel_p`, `rapid_abs`,
  `line_abs`, `raster_map`, `raster8`, `raster1`, `raster_rle`, `best_raster`,
  `laser`, `air`, `dwell`, `sync`.
- `struct Packer { seq: u16, cur: Vec<u8>, lines: Vec<String> }` with `add(op)`,
  `raster_row(pixels, pitch, reverse)` (splits long rows), `finish()`. Frames are
  `">" + base64::STANDARD.encode(frame)`; the `base64` crate is already a dependency.
- Unit tests: assert the six example lines from `flb_encode.py --example` byte for byte.

Coordinates: FluidFire works in mm in G90 absolute; use `rapid_abs`/`line_abs`
for path starts (they honour the work offset, same as `G0 X.. Y..`), and
`line_rel` for path segments (smaller). Keep a µm-rounded "current position"
in the encoder and emit deltas from the rounded value so errors don't accumulate.

## 2. `src/gcode.rs`: emit bytecode instead of text where it pays

The cleanest change is an output abstraction for `Emitter`:

- Add `enum Output { Gcode, Bytecode }` to `JobOptions` (default `Gcode`).
- `Emitter::rapid()` / `Emitter::cut()`: in bytecode mode push ops into a `flb::Packer`
  instead of formatting `G0`/`G1` (keep the same de-duplication of feed/S).
  Before any raw G-code `line()` (header, `M8/M9`, `M5`), flush the packer so ordering is kept.
- `emit_images()`: this is where most of the gain is. Instead of building
  `runs` and calling `e.cut()` per run, emit per row:
  `raster_map(smin, smax)` once per layer, `line_rel_p(±overscan, 0, 0)`, then
  `packer.raster_row(pixel_bytes, step, rev)` with `pixel = 0` for off and
  `1..255` for power (Threshold/FloydSteinberg: 0/255 → the 1-bit op is chosen
  automatically; Grayscale: `1 + round(d * 254)`), then the overscan-out move.
  Keep `smin/smax` from `e.power_s(layer.min_power/power)`.
- `emit_fill()`: same as images but with only 0/255 pixels at `layer.interval` pitch,
  or keep vector `line_rel_p` segments (already short).
- `emit_lines()`: `rapid_abs` + `line_rel` per vertex.
- `generate()` keeps the text header `G21`, `G90`, `M4 S0` and footer `M5`, `M9`
  (or uses `laser(4)`/`air()` ops; either works).
- `frame()` can stay G-code.
- `interpret()` (preview/time estimate) only understands G-code. Either keep
  generating G-code for the preview and bytecode only for sending (simplest:
  generate both), or add an FLB decoder to `interpret()`. Recommended: generate
  both from the same plan; the preview is unchanged.

## 3. `src/device.rs`

- `StartJob`: currently strips everything after `;` and trims lines. Base64
  never contains `;`, so frames pass unchanged; no change needed.
- `RX_BUFFER = 127` (character counting): a frame can be up to 253 chars (189 bytes), so
  with 127 only one frame is in flight (the `in_flight.is_empty()` escape in
  `pump()` lets it through). FluidNC acks one line at a time per channel and
  queues up to ~1 KB more, so raising the limit for FLB jobs to ~512 keeps
  the pipe full. Suggest `const RX_BUFFER_FLB: usize = 512;` used when the job
  contains frames.
- `handle_line()`: `error:3` preceded by `[MSG:ERR: Bytecode frame rejected: ...]`
  means the frame never ran; optionally resend it once (same line, same seq,
  duplicate-safe). Otherwise treat errors as today.
- Capability probe after connect: send `>AQAAAHTy` (NOP). `ok` → FLB available;
  `error:20` (or any error) → fall back to G-code. Store as `Worker.flb: bool`
  and report it in a new `DevEvent::Capabilities { flb: bool }` (or reuse `Log`).
- `Simulator` (`exec_line`): add handling of `>` lines (decode with `flb.rs`
  and move `pos`) or reply `error:20` so the app falls back.
- Stop / pause / `?` polling: unchanged (realtime bytes work mid-frame).

## 4. `src/app.rs`

- `prepare_start()`: call `gcode::generate` with `Output::Bytecode` when the
  machine setting is on and the device reported FLB; keep a G-code copy for
  `interpret()` (stats/preview).
- `start_job()`: unchanged for streaming (lines are lines). For WiFi SD upload,
  frames also run from SD (`$SD/Run`), so `UploadAndRun` works as is; name the file
  `fluidfire.nc` as today.
- Machine-settings UI: a "Use bytecode (FLB) when available" checkbox.

## 5. `src/model.rs` / `src/machine.rs`

- `Settings`: add `pub flb: bool` (default `true`, serde default for old files).
- `machine::parse_config()`: read `laser_bytecode: true` from `$Config/Dump` into
  `MachineConfig.laser_bytecode: Option<bool>`, so Machine setup can show/enable it.

## 6. Tests to add on the host

- `flb.rs`: golden vectors; packer never emits a line > 253 chars (189-byte frame); raster
  rows split across frames sum to the original pixel count.
- `gcode.rs`: for the existing image tests, decode the bytecode output and check
  the burned runs equal those of the G-code path (same `(x0,x1,S)` list).
- `device.rs`: the existing fake telnet test streaming a mixed G-code + FLB job.
