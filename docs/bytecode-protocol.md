# FluidNC Laser Bytecode (FLB) protocol, version 1

FLB lets a host send laser jobs to FluidNC as compact, CRC-checked binary
"bytecode" instead of (or mixed with) G-code text. It is inspired by the
Lihuiyu M2 Nano / LHYMICRO-GL protocol used in K40 lasers: short packets of
7-bit-safe ASCII carrying dense motion and raster codes, each with a CRC. It is
**not** byte-compatible with LHYMICRO-GL (see "Design choices" below).

Firmware: `FluidNC/src/Bytecode/`. Reference host encoder: `tools/flb_encode.py`.

## 1. Enabling

Add to `config.yaml` (top level):

```yaml
laser_bytecode: true
```

The machine must have a laser spindle (see §10 for CO2 PSU wiring; `Laser:` section; FluidNC's
"rate adjusted" spindle). With `laser_bytecode` off (the default) a frame line is
passed to the G-code parser, which rejects it (`error:20` or similar), so
nothing changes for existing users. A host can probe support by sending a NOP
frame (`>AQAAAHTy`, see §6): `ok` means enabled.

## 2. Transport: one frame = one line

A frame is one text line:

```
'>' base64(frame_bytes) '\n'
```

* Standard base64 alphabet (`A-Z a-z 0-9 + /`), `=` padding optional.
* Max line length: FluidNC's line buffer holds 254 characters
  (`Channel::maxLine` is 255 including the terminating NUL, and
  `Channel::lineComplete()` stores a character only while
  `_linelen < maxLine - 1`; anything longer is silently dropped). So a
  frame line (`>` + base64) is at most **253 characters**, and a frame is at
  most **189 binary bytes** (252 base64 characters after the `>`, padded or
  not). 190 bytes would be 256 base64 characters padded (254 unpadded), i.e.
  a 255-257 character line, which gets truncated. The firmware decoder
  accepts up to 200 bytes, but only 189 can arrive intact on a line.
* Because a frame is a normal line, **nothing about the connection changes**:
  - It works on every channel: USB/UART serial, telnet (port 23), WebSocket,
    Bluetooth, and **from a file on the SD card / LocalFS** (`$SD/Run`), since
    file jobs go through the same `execute_line()`.
  - Flow control is unchanged: each frame is answered with exactly one
    `ok` or `error:N`, in order, like a G-code line. GRBL character counting
    works; count the frame's characters + 1 for the newline.
  - Realtime commands (`?`, `!`, `~`, `0x18`, `0x80..` overrides) keep working at
    any time, even in the middle of a frame, because base64 never contains them.
  - Status reports (`<Run|MPos:...|FS:...>`), alarms, feed hold, overrides
    and soft limits are the ordinary FluidNC ones.
* **Switching modes** is per line: a line starting with `>` is bytecode,
  anything else is G-code / `$` commands as before. There is no mode state to
  enter or leave. Bytecode updates the G-code modal state (position, feed `F`,
  power `S`, `M3/M4/M5`, `M8/M9`), so G-code after bytecode continues from
  the right place and vice versa.

## 3. Frame layout (binary, little endian)

| Offset | Size | Field |
| --- | --- | --- |
| 0 | 1 | version = `0x01` |
| 1 | 2 | seq, u16 LE (host counter, +1 per frame, wraps) |
| 3 | n | ops, back to back |
| 3+n | 2 | CRC-16/CCITT-FALSE of bytes 0..3+n-1, u16 LE |

CRC-16/CCITT-FALSE: poly `0x1021`, init `0xFFFF`, no reflection, no final XOR
(check value: "123456789" → `0x29B1`).

The whole frame is validated (base64, length, CRC, version, every op's
encoding and value ranges) **before anything executes**. A frame that fails
validation is answered with `[MSG:ERR: Bytecode frame rejected: <reason>]` then
`error:3` and has no effect, so the host can simply resend it.

**Duplicate suppression:** if a frame's seq equals the seq of the last frame
that executed successfully, it is acknowledged with `ok` and skipped. This makes
"resend after a lost ok" safe. A frame that fails *during* execution (e.g. soft
limit) clears the remembered seq.

## 4. Value encodings

* **varint**: unsigned LEB128 (7 bits per byte, low first, high bit = more), max 5 bytes.
* **zz**: signed value, zigzag-encoded (`(v << 1) ^ (v >> 31)`) then varint.
* Lengths/positions are integer **micrometres** (µm). Feed is **mm/min**
  (integer). Power is in FluidNC **S units** (the `speed_map` scale, e.g. 0..1000).

## 5. Ops

| Code | Name | Arguments | Effect (G-code equivalent) |
| --- | --- | --- | --- |
| 0x00 | NOP | – | nothing (probe / keep-alive) |
| 0x01 | FEED | varint mm/min | `F` |
| 0x02 | POWER | varint S | `S` for following burn moves |
| 0x03 | RAPID_REL | zz dx, zz dy (µm) | `G0` relative, laser off |
| 0x04 | LINE_REL | zz dx, zz dy (µm) | `G1` relative at current F and S |
| 0x05 | LINE_REL_P | zz dx, zz dy, varint S | sets S, then LINE_REL |
| 0x06 | RAPID_ABS | zz x, zz y (µm) | `G0` absolute in the current work coordinates (G54.. + G92) |
| 0x07 | LINE_ABS | zz x, zz y (µm) | `G1` absolute, work coordinates |
| 0x08 | RASTER_MAP | varint Smin, varint Smax | pixel value mapping for rasters (default 0..1000) |
| 0x09 | RASTER8 | u8 flags, varint pitch µm, varint n, n × u8 | n pixels, one byte each |
| 0x0A | RASTER1 | u8 flags, varint pitch µm, varint n, ⌈n/8⌉ bytes | n pixels, 1 bit each, MSB first; 1 = Smax |
| 0x0B | RASTER_RLE | u8 flags, varint pitch µm, varint runs, runs × (varint len, u8 value) | run-length pixels |
| 0x0C | LASER | u8 3 / 4 / 5 | `M3` / `M4` / `M5` |
| 0x0D | AIR | u8 8 / 9 | `M8` / `M9` |
| 0x0E | DWELL | varint ms | `G4` (waits for motion to finish first) |
| 0x0F | SYNC | – | wait until all buffered motion has finished |

Only X and Y move; other axes keep their position.

### Rasters

A raster op scans from the **current position** along X (or Y if flag
`0x02`), in the + direction (or − if flag `0x01`), one pixel per `pitch`, at the
current FEED. It ends at `start ± n × pitch`. Pixel value `0` = laser off;
`1..255` maps linearly to `Smin..Smax` of RASTER_MAP:
`S = Smin + ((Smax-Smin)*(v-1) + 127) / 254` (integer).

The firmware merges adjacent pixels with equal S and plans one `G1` block per run
(blank runs are fed at the scan speed with S=0, not rapided, so the head keeps
constant speed). Overscan, the move to the next row and bidirectional order are
up to the host (use LINE_REL_P with S=0 and RAPID_REL). A row longer than a
frame is split into several raster ops; consecutive ops continue seamlessly
because each starts where the previous ended.

With `M4` (recommended), FluidNC scales laser power with actual speed, as for G-code.

## 6. Example byte sequences

Generated with `python3 tools/flb_encode.py --example` and checked by the
firmware unit tests (`FluidNC/tests/test_unit/BytecodeTest.cpp`).

| Meaning | Line | Frame bytes (hex) |
| --- | --- | --- |
| seq 1: F600, S800, G1 X+10 Y+0 (relative) | `>AQEAAdgEAqAGBKCcAQBsAQ==` | `01 0100 | 01 d804 | 02 a006 | 04 a09c01 00 | 6c01` |
| seq 2: G0 X10 Y20 (work coords) | `>AQIABqCcAcC4AhJC` | `01 0200 | 06 a09c01 c0b802 | 1242` |
| seq 3: map 0..1000, 4 px @0.1 mm: 0,255,128,255 | `>AQMACADoBwkAZAQA/4D/SmE=` | `01 0300 | 08 00 e807 | 09 00 64 04 00ff80ff | 4a61` |
| seq 4: 16 px 1-bit, reverse, 0.1 mm: 11110000 10101010 | `>AQQACgFkEPCqTgc=` | `01 0400 | 0a 01 64 10 f0aa | 4e07` |
| seq 5: RLE 0.08 mm: 3×0, 10×255, 2×0 | `>AQUACwBQAwMACv8CAOaE` | `01 0500 | 0b 00 50 03 0300 0aff 0200 | e684` |
| seq 6: M4, M8 | `>AQYADAQNCOig` | `01 0600 | 0c04 | 0d08 | e8a0` |

(`|` separates header, ops and CRC for reading; it is not on the wire.)

Breaking down seq 1: `01` version, `01 00` seq=1, `01 d8 04` FEED 600
(600 = 0x258 → LEB128 `d8 04`), `02 a0 06` POWER 800, `04 a0 9c 01 00`
LINE_REL dx = zz(10000) = 20000 → `a0 9c 01`, dy = 0, then CRC `0x016c` LE.

## 7. Errors

| Reply | Meaning |
| --- | --- |
| `ok` | frame executed (motion queued in the planner) or duplicate skipped |
| `error:3` + `[MSG:ERR: Bytecode frame rejected: ...]` | invalid frame, nothing executed, resend is safe |
| `error:17` | no laser spindle configured |
| `error:22` | burn move with feed 0 (send FEED first) |
| `error:9` | alarm / locked (same as G-code) |
| other | error from the planner/limits; the frame may be partly executed |
| `error:20` | firmware without FLB, or `laser_bytecode: false` |

During a file job (`$SD/Run`) any frame error raises the usual G-code-error alarm.

## 8. Design choices

* **Line framing + base64 instead of a raw binary stream.** A raw stream would
  need its own mode switch, its own realtime-character escaping (FluidNC treats
  `?!~`, `0x18` and all bytes ≥ `0x80` as realtime/UTF-8 pin events at the channel
  layer) and its own resynchronisation. Lines give all of that for free, keep
  feed hold / reset / status working mid-transfer, and let FLB run from the SD
  card. LHYMICRO-GL makes the same trade (7-bit ASCII packets). The cost is 33 %
  base64 overhead, which still leaves FLB far smaller than G-code (a grayscale
  pixel is ~1.33 characters vs ~15–20 for a `G1 X.. S..` line).
* **Execution through the normal planner.** Ops become `mc_linear()` calls with
  the same `plan_line_data_t` the G-code path builds, on the protocol task.
  Timing, acceleration, M4 dynamic power, soft limits and overrides are FluidNC's.
  One frame can produce many planner blocks without the per-line task hand-off
  (~1 ms each) that limits G-code streaming to ~1000 lines/s.
* **Not LHYMICRO-GL compatible.** LHYMICRO-GL is tied to the M2 Nano's
  stepper-level timing (speed codes are timer values, moves are step counts,
  power is on/off only). FluidNC plans in mm with acceleration and grayscale
  power, so byte compatibility would add a translation layer and lose features
  without letting K40 software (which also needs the M2 USB chip) talk to it.
* **Stateless frames.** Every frame is interpreted against the current machine
  state, so frames can be resent, mixed with G-code and stored in files.

## 9. Limits

* **1-bit and single-power rasters** (`RASTER1`, and binary/single-power
  `RASTER_RLE` / `RASTER8` ops) execute as a **single planner block** (up to
  2,048 pixels per block, chunked seamlessly for wider RLE ops) whose bitmap is
  read directly inside the step ISR, toggling L per motor step with exact
  integer Bresenham step-to-pixel mapping. High-speed dithered and threshold
  engraving is therefore **not** bounded by `planner_blocks`.
* **Multi-level grayscale rasters** (`RASTER8` / `RASTER_RLE` with 2+ distinct
  nonzero power levels) still plan one block per equal-power run, so planner
  look-ahead can bound speed on very short runs; raise `planner_blocks` (e.g.
  32–64) or use a coarser pitch when engraving high-speed grayscale.
* X/Y only. No arcs (send `G2/G3` as G-code, or segment on the host).

## 10. Wiring and config for a CO2 laser PSU (MKS DLC32 v2.1)

A typical CO2 PSU has two control inputs: **IN** (power level, 0-5 V or PWM)
and **L** (fire / laser enable, **active low**). FLB works with the normal
FluidNC `Laser:` spindle; nothing bytecode-specific is configured here.

| PSU | DLC32 v2.1 | Notes |
| --- | --- | --- |
| IN | `output_pin: gpio.32` (laser PWM header) | 3.3 V PWM; the PSU must accept 3.3 V PWM or use an RC filter / level shifter as its manual requires |
| L | `enable_pin: gpio.25` (LCD header) via NPN transistor or optocoupler | GPIO high → transistor on → L pulled low (fire). Check the polarity of your stage; add `:low` to the pin if your stage inverts the other way |
| GND | GND | common ground with the PSU's signal ground |

The gpio.25 choice is an example; use any free output pin and verify it
against your board's schematic and the pin assignments in your `config.yaml`
(the LCD header pins are shared with the display). Do not drive L directly from a
GPIO unless the PSU's L input is specified for 3.3 V logic and the current is low.

```yaml
laser_bytecode: true      # enable FLB lines (this document)

Laser:
  output_pin: gpio.32     # -> PSU IN (fixed PWM power level)
  enable_pin: gpio.25     # -> NPN/optocoupler -> PSU L (active low at the PSU, fast fire gate)
  pwm_hz: 5000
  speed_map: 0=0% 1000=100%   # S0 must map to duty 0
  fixed_pwm: true         # M2 Nano mode: hold IN at fixed PWM, rapidly fire/gate with L
  disable_with_s0: true   # also release enable whenever S is 0
  s0_with_disable: true   # M5 also forces S0
  off_on_alarm: true
```

### M2 Nano mode (`fixed_pwm: true`) vs `disable_with_s0`

CO2 laser PSUs typically filter **IN** (the PWM/0–5 V power input) with an RC time
constant of several milliseconds, while **L** (the active-low fire input) switches in
tens of microseconds. Dropping IN to 0 on every blank raster pixel or rapid discharges
that filter and starves short high-speed pulses.

With `fixed_pwm: true` (requires `enable_pin`; if `enable_pin` is omitted, FluidNC logs
a config error and falls back to normal PWM):

* **IN (`output_pin`) stays fixed** at the commanded laser power across rapids, blank
  raster runs, overscans, S0 moves, acceleration ramps (M4 velocity scaling is skipped),
  and end-of-motion stops. It only changes when a different nonzero power is commanded,
  and drops to 0 on `M5`, feed hold, reset, or alarm (`off_on_alarm: true`).
* **L (`enable_pin`) rapidly fires and gates the beam** from the step ISR: for
  1-bit (`RASTER1`) and single-power (`RASTER_RLE` / `RASTER8`) raster ops, the
  row executes as a single planner block and the step ISR reads the packed
  bitmap directly on every physical motor step, toggling L only on pixel
  transitions. For vector moves and multi-level grayscale runs, L switches at
  segment boundaries (asserted when `S > 0`, released on blank runs, overscans,
  rapids, `S0` moves, and when motion stops in `M4`).
* **Pre-charging IN:** `M4 S<n>` and bytecode `POWER` / `RASTER_MAP` (when the planner
  is idle) pre-charge IN to the target duty while keeping L released, so the PSU's IN
  filter is already settled before the first pixel fires.
* **Without `fixed_pwm`** (`fixed_pwm: false`, default) and `disable_with_s0: true`, both
  IN and L drop to 0 on blank runs and rapids, and M4 velocity-scales IN as usual.

Timing caveats:

* Enable is switched directly from the step ISR (< 1 µs GPIO write), with no
  PWM register writes when IN is already at the fixed duty. For single-block
  bitmap rasters, pixel-to-step alignment is exact to a single motor step across
  AMASS levels and segment boundaries. The dominant delays are the
  transistor/optocoupler (typically 5–50 µs) and the PSU's own response to L
  (CO2 PSUs are usually 10–100 µs rise, tens of µs fall).
* Raster rows should still keep overscan (see §5) so the head is at constant speed when L
  fires across the image.
