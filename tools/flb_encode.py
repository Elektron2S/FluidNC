#!/usr/bin/env python3
"""FluidNC Laser Bytecode (FLB) reference encoder.

Host-side reference implementation of docs/bytecode-protocol.md.  Use it to
generate sample jobs, to cross-check another encoder (e.g. a Rust one in
FluidFire / inkscape-fluidnc-laser), or to stream a job:

    python3 tools/flb_encode.py --selftest
    python3 tools/flb_encode.py --sample > sample.flb     # G-code + '>' lines
    python3 tools/flb_encode.py --example                 # doc example lines

Only the Python standard library is used.
"""
import argparse
import base64
import struct
import sys

MARKER = ">"
VERSION = 1
MAX_FRAME = 189  # binary bytes that fit in one line: '>' + 252 base64 chars = 253 chars
MAX_LINE = 253   # FluidNC keeps 254 chars per line (maxLine 255 incl. NUL); 253 leaves one spare

OP_NOP, OP_FEED, OP_POWER, OP_RAPID_REL, OP_LINE_REL, OP_LINE_REL_P = 0x00, 0x01, 0x02, 0x03, 0x04, 0x05
OP_RAPID_ABS, OP_LINE_ABS, OP_RASTER_MAP, OP_RASTER8, OP_RASTER1, OP_RASTER_RLE = 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B
OP_LASER, OP_AIR, OP_DWELL, OP_SYNC = 0x0C, 0x0D, 0x0E, 0x0F

RASTER_REVERSE = 0x01
RASTER_AXIS_Y = 0x02


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no xorout)."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def varint(v: int) -> bytes:
    if v < 0:
        raise ValueError("varint must be >= 0")
    out = bytearray()
    while True:
        b = v & 0x7F
        v >>= 7
        if v:
            out.append(b | 0x80)
        else:
            out.append(b)
            return bytes(out)


def zigzag(v: int) -> bytes:
    return varint((v << 1) ^ (v >> 31) if v < 0 else v << 1)


def um(mm: float) -> int:
    return int(round(mm * 1000.0))


# ---------------------------------------------------------------- op builders
def feed(mm_min): return bytes([OP_FEED]) + varint(int(round(mm_min)))
def power(s): return bytes([OP_POWER]) + varint(int(s))
def rapid_rel(dx, dy): return bytes([OP_RAPID_REL]) + zigzag(um(dx)) + zigzag(um(dy))
def line_rel(dx, dy): return bytes([OP_LINE_REL]) + zigzag(um(dx)) + zigzag(um(dy))
def line_rel_p(dx, dy, s): return bytes([OP_LINE_REL_P]) + zigzag(um(dx)) + zigzag(um(dy)) + varint(int(s))
def rapid_abs(x, y): return bytes([OP_RAPID_ABS]) + zigzag(um(x)) + zigzag(um(y))
def line_abs(x, y): return bytes([OP_LINE_ABS]) + zigzag(um(x)) + zigzag(um(y))
def raster_map(smin, smax): return bytes([OP_RASTER_MAP]) + varint(smin) + varint(smax)
def laser(mode): return bytes([OP_LASER, mode])          # 3, 4 or 5
def air(on): return bytes([OP_AIR, 8 if on else 9])
def dwell(ms): return bytes([OP_DWELL]) + varint(ms)
def sync(): return bytes([OP_SYNC])


def _rflags(reverse, axis_y):
    return (RASTER_REVERSE if reverse else 0) | (RASTER_AXIS_Y if axis_y else 0)


def raster8(pixels, pitch_mm, reverse=False, axis_y=False):
    """pixels: iterable of 0..255 (0 = off, 1..255 -> Smin..Smax). In scan order."""
    px = bytes(pixels)
    return bytes([OP_RASTER8, _rflags(reverse, axis_y)]) + varint(um(pitch_mm)) + varint(len(px)) + px


def raster1(bits, pitch_mm, reverse=False, axis_y=False):
    """bits: iterable of bools, in scan order. 1 burns at Smax."""
    bits = [1 if b else 0 for b in bits]
    packed = bytearray((len(bits) + 7) // 8)
    for i, b in enumerate(bits):
        if b:
            packed[i >> 3] |= 0x80 >> (i & 7)
    return bytes([OP_RASTER1, _rflags(reverse, axis_y)]) + varint(um(pitch_mm)) + varint(len(bits)) + bytes(packed)


def raster_rle(pixels, pitch_mm, reverse=False, axis_y=False):
    runs = []
    for v in pixels:
        if runs and runs[-1][1] == v:
            runs[-1][0] += 1
        else:
            runs.append([1, v])
    body = b"".join(varint(n) + bytes([v]) for n, v in runs)
    return bytes([OP_RASTER_RLE, _rflags(reverse, axis_y)]) + varint(um(pitch_mm)) + varint(len(runs)) + body


def best_raster(pixels, pitch_mm, reverse=False, axis_y=False):
    """Smallest encoding of one raster span (1-bit if only 0/255, else min(8-bit, RLE))."""
    pixels = list(pixels)
    cands = [raster8(pixels, pitch_mm, reverse, axis_y), raster_rle(pixels, pitch_mm, reverse, axis_y)]
    if all(p in (0, 255) for p in pixels):
        cands.append(raster1([p == 255 for p in pixels], pitch_mm, reverse, axis_y))
    return min(cands, key=len)


# ---------------------------------------------------------------- framing
def frame(seq: int, ops: bytes) -> str:
    body = bytes([VERSION]) + struct.pack("<H", seq & 0xFFFF) + ops
    raw = body + struct.pack("<H", crc16(body))
    if len(raw) > MAX_FRAME:
        raise ValueError(f"frame too long: {len(raw)} > {MAX_FRAME}")
    return MARKER + base64.b64encode(raw).decode("ascii")


class Packer:
    """Packs ops into as few frames as possible. Ops are never split."""

    OVERHEAD = 5

    def __init__(self, seq=1):
        self.seq = seq
        self.cur = bytearray()
        self.lines = []

    def add(self, op: bytes):
        if len(op) + self.OVERHEAD > MAX_FRAME:
            raise ValueError("single op too large for one frame; split it")
        if len(self.cur) + len(op) + self.OVERHEAD > MAX_FRAME:
            self.flush()
        self.cur += op

    def flush(self):
        if self.cur:
            self.lines.append(frame(self.seq, bytes(self.cur)))
            self.seq = (self.seq + 1) & 0xFFFF
            self.cur = bytearray()

    def raster_row(self, pixels, pitch_mm, reverse=False, axis_y=False):
        """Adds a raster span of any length, chunked so each chunk fits a frame."""
        pixels = list(pixels)
        chunk = MAX_FRAME - self.OVERHEAD - 8
        for i in range(0, len(pixels), chunk):
            self.add(best_raster(pixels[i:i + chunk], pitch_mm, reverse, axis_y))

    def finish(self):
        self.flush()
        return self.lines


# ---------------------------------------------------------------- decoder (for tests)
def decode(line: str):
    assert line.startswith(MARKER)
    raw = base64.b64decode(line[1:])
    body, crc = raw[:-2], struct.unpack("<H", raw[-2:])[0]
    if crc16(body) != crc:
        raise ValueError("crc")
    return body[0], struct.unpack("<H", body[1:3])[0], body[3:]


# ---------------------------------------------------------------- samples
def sample_job():
    """A small job: a 10 mm square cut plus a 64x16 px grayscale gradient raster."""
    out = ["G21", "G90", "M4 S0"]
    p = Packer(seq=1)
    p.add(feed(600))
    p.add(power(800))
    p.add(rapid_abs(10, 10))
    for dx, dy in ((10, 0), (0, 10), (-10, 0), (0, -10)):
        p.add(line_rel(dx, dy))
    pitch = 0.1
    p.add(feed(3000))
    p.add(raster_map(50, 1000))
    p.add(rapid_abs(30 - 2, 10))  # 2 mm overscan
    for row in range(16):
        rev = row % 2 == 1
        px = [int(255 * c / 63) for c in range(64)]
        if rev:
            px.reverse()
        p.add(line_rel_p(-2 if rev else 2, 0, 0))  # overscan in
        p.raster_row(px, pitch, reverse=rev)
        p.add(line_rel_p(-2 if rev else 2, 0, 0))  # overscan out
        p.add(rapid_rel(0, pitch))
    out += p.finish()
    out += ["M5", "M9"]
    return out


def example_lines():
    return {
        "feed600_power800_line10": frame(1, feed(600) + power(800) + line_rel(10, 0)),
        "rapid_abs_10_20": frame(2, rapid_abs(10, 20)),
        "raster8_4px": frame(3, raster_map(0, 1000) + raster8([0, 255, 128, 255], 0.1)),
        "raster1_16px": frame(4, raster1([1, 1, 1, 1, 0, 0, 0, 0, 1, 0, 1, 0, 1, 0, 1, 0], 0.1, reverse=True)),
        "raster_rle": frame(5, raster_rle([0] * 3 + [255] * 10 + [0] * 2, 0.08)),
        "laser_m4_air_on": frame(6, laser(4) + air(True)),
    }


def selftest():
    assert crc16(b"123456789") == 0x29B1
    assert varint(300) == b"\xac\x02"
    assert zigzag(-1) == b"\x01" and zigzag(1) == b"\x02"
    for name, line in example_lines().items():
        v, seq, ops = decode(line)
        assert v == VERSION, name
        assert len(line) <= MAX_LINE, name
    job = sample_job()
    assert all(len(l) <= MAX_LINE for l in job)
    # The largest allowed frame must fit a line, with and without padding
    big = frame(7, bytes([OP_NOP]) * (MAX_FRAME - 5))
    assert len(big) <= MAX_LINE, len(big)
    assert len(big.rstrip("=")) <= MAX_LINE
    try:
        frame(8, bytes([OP_NOP]) * (MAX_FRAME - 4))
        raise AssertionError("frame over MAX_FRAME accepted")
    except ValueError:
        pass
    # 8-bit raster of 64 px compresses better than 16 G1 lines per row
    print(f"selftest ok: {len(job)} lines, {sum(len(l) + 1 for l in job)} bytes for sample job")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--sample", action="store_true")
    ap.add_argument("--example", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        selftest()
    if a.sample:
        print("\n".join(sample_job()))
    if a.example:
        for k, v in example_lines().items():
            raw = base64.b64decode(v[1:])
            print(f"{k}\n  line: {v}\n  hex:  {raw.hex(' ')}")
    if not (a.selftest or a.sample or a.example):
        ap.print_help()
