// Copyright (c) 2026 - Raul Trombin
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

// FluidNC Laser Bytecode (FLB) - frame decoder.
//
// This file is deliberately self-contained (no FluidNC/Arduino/FreeRTOS
// includes) so that it builds in the host unit-test environment.  It turns
// one text line of the form ">" + base64(frame) into a validated list of ops.
// Nothing is executed here; see BytecodeExec.cpp for the motion side.
//
// See docs/bytecode-protocol.md for the wire format.

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace Bytecode {
    constexpr char    LineMarker   = '>';
    constexpr uint8_t Version      = 1;
    constexpr size_t  MaxFrame     = 200;  // binary bytes; a line holds at most 189 (254-char line buffer)

    enum class Op : uint8_t {
        Nop       = 0x00,
        Feed      = 0x01,  // varint mm/min
        Power     = 0x02,  // varint S
        RapidRel  = 0x03,  // zz dx, zz dy (um)
        LineRel   = 0x04,  // zz dx, zz dy (um)
        LineRelP  = 0x05,  // zz dx, zz dy (um), varint S
        RapidAbs  = 0x06,  // zz x, zz y (um, work coordinates)
        LineAbs   = 0x07,  // zz x, zz y (um, work coordinates)
        RasterMap = 0x08,  // varint Smin, varint Smax
        Raster8   = 0x09,  // u8 flags, varint pitch_um, varint n, n x u8
        Raster1   = 0x0A,  // u8 flags, varint pitch_um, varint n, ceil(n/8) bytes MSB first
        RasterRle = 0x0B,  // u8 flags, varint pitch_um, varint runs, runs x (varint len, u8 value)
        Laser     = 0x0C,  // u8: 3 (M3 constant), 4 (M4 dynamic), 5 (off)
        Air       = 0x0D,  // u8: 8 (on), 9 (off)
        Dwell     = 0x0E,  // varint ms
        Sync      = 0x0F,  // wait until all buffered motion is done
    };

    // Raster flags
    constexpr uint8_t RasterReverse = 0x01;  // move towards negative coordinates
    constexpr uint8_t RasterAxisY   = 0x02;  // scan along Y instead of X

    enum class Status : uint8_t {
        Ok = 0,
        NotFrame,       // line does not start with the marker
        BadBase64,
        TooShort,
        TooLong,
        BadVersion,
        BadCrc,
        Truncated,      // an op ran past the end of the payload
        UnknownOp,
        BadValue,
    };

    const char* statusString(Status s);

    struct Instr {
        Op             op;
        uint8_t        flags  = 0;
        int32_t        a      = 0;  // dx / x / feed / power / Smin / pitch / ms / mode
        int32_t        b      = 0;  // dy / y / Smax / pixel or run count
        int32_t        c      = 0;  // S for LineRelP
        const uint8_t* data   = nullptr;  // raster payload (points into Frame::bytes)
        uint32_t       length = 0;        // raster: total pixels along the scan
    };

    struct Frame {
        uint8_t              version = 0;
        uint16_t             seq     = 0;
        std::vector<uint8_t> bytes;  // decoded binary frame
        std::vector<Instr>   instrs;
    };

    uint16_t crc16(const uint8_t* data, size_t len);  // CRC-16/CCITT-FALSE

    // Decodes standard base64 (padding optional).  Returns false on bad input.
    bool base64Decode(const char* text, size_t len, std::vector<uint8_t>& out);

    // Decodes a whole line (marker included).  On success frame.instrs is valid.
    Status decodeLine(const char* line, Frame& frame);

    // Expands a raster instruction into runs of equal power, merging adjacent
    // pixels of the same value.  cb(pixels, sValue) is called per run; sValue 0
    // means laser off.  Pixel value v (1..255) maps linearly to Smin..Smax.
    template <typename CB>
    void rasterRuns(const Instr& in, int32_t sMin, int32_t sMax, CB cb) {
        auto map = [&](uint8_t v) -> int32_t {
            if (v == 0) {
                return 0;
            }
            return sMin + (int32_t)(((int64_t)(sMax - sMin) * (v - 1) + 127) / 254);
        };
        int32_t  cur   = -1;
        uint32_t count = 0;
        auto     push  = [&](int32_t s, uint32_t n) {
            if (n == 0) {
                return;
            }
            if (s == cur) {
                count += n;
                return;
            }
            if (count) {
                cb(count, cur);
            }
            cur   = s;
            count = n;
        };
        switch (in.op) {
            case Op::Raster8:
                for (uint32_t i = 0; i < in.length; i++) {
                    push(map(in.data[i]), 1);
                }
                break;
            case Op::Raster1:
                for (uint32_t i = 0; i < in.length; i++) {
                    bool on = (in.data[i >> 3] >> (7 - (i & 7))) & 1;
                    push(on ? sMax : 0, 1);
                }
                break;
            case Op::RasterRle: {
                // data points at the run list; re-parse it (already validated)
                const uint8_t* p = in.data;
                for (int32_t r = 0; r < in.b; r++) {
                    uint32_t len = 0;
                    int      sh  = 0;
                    while (true) {
                        uint8_t byte = *p++;
                        len |= uint32_t(byte & 0x7f) << sh;
                        sh += 7;
                        if (!(byte & 0x80)) {
                            break;
                        }
                    }
                    push(map(*p++), len);
                }
                break;
            }
            default:
                return;
        }
        if (count) {
            cb(count, cur);
        }
    }
}
