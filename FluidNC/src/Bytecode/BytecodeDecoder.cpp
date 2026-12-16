// Copyright (c) 2026 - Raul Trombin
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#include "BytecodeDecoder.h"

#include <cstring>

namespace Bytecode {
    const char* statusString(Status s) {
        switch (s) {
            case Status::Ok:
                return "ok";
            case Status::NotFrame:
                return "not a bytecode frame";
            case Status::BadBase64:
                return "bad base64";
            case Status::TooShort:
                return "frame too short";
            case Status::TooLong:
                return "frame too long";
            case Status::BadVersion:
                return "unsupported frame version";
            case Status::BadCrc:
                return "CRC mismatch";
            case Status::Truncated:
                return "op truncated";
            case Status::UnknownOp:
                return "unknown op";
            case Status::BadValue:
                return "bad op value";
        }
        return "?";
    }

    uint16_t crc16(const uint8_t* data, size_t len) {
        uint16_t crc = 0xFFFF;
        for (size_t i = 0; i < len; i++) {
            crc ^= uint16_t(data[i]) << 8;
            for (int b = 0; b < 8; b++) {
                crc = (crc & 0x8000) ? uint16_t((crc << 1) ^ 0x1021) : uint16_t(crc << 1);
            }
        }
        return crc;
    }

    static int b64val(char c) {
        if (c >= 'A' && c <= 'Z') {
            return c - 'A';
        }
        if (c >= 'a' && c <= 'z') {
            return c - 'a' + 26;
        }
        if (c >= '0' && c <= '9') {
            return c - '0' + 52;
        }
        if (c == '+') {
            return 62;
        }
        if (c == '/') {
            return 63;
        }
        return -1;
    }

    bool base64Decode(const char* text, size_t len, std::vector<uint8_t>& out) {
        out.clear();
        // strip trailing whitespace and padding
        while (len && (text[len - 1] == ' ' || text[len - 1] == '\t' || text[len - 1] == '\r')) {
            len--;
        }
        size_t pad = 0;
        while (len && text[len - 1] == '=' && pad < 2) {
            len--;
            pad++;
        }
        if (len % 4 == 1) {
            return false;
        }
        if (pad && ((len + pad) % 4) != 0) {
            return false;
        }
        uint32_t acc  = 0;
        int      bits = 0;
        for (size_t i = 0; i < len; i++) {
            int v = b64val(text[i]);
            if (v < 0) {
                return false;
            }
            acc = (acc << 6) | uint32_t(v);
            bits += 6;
            if (bits >= 8) {
                bits -= 8;
                out.push_back(uint8_t(acc >> bits));
            }
        }
        // leftover bits must be zero (canonical encoding)
        if (bits && (acc & ((1u << bits) - 1))) {
            return false;
        }
        return true;
    }

    namespace {
        struct Reader {
            const uint8_t* p;
            const uint8_t* end;
            bool           ok = true;

            uint8_t u8() {
                if (p >= end) {
                    ok = false;
                    return 0;
                }
                return *p++;
            }
            uint32_t varint() {
                uint32_t v = 0;
                for (int sh = 0; sh < 35; sh += 7) {
                    uint8_t b = u8();
                    if (!ok) {
                        return 0;
                    }
                    v |= uint32_t(b & 0x7f) << sh;
                    if (!(b & 0x80)) {
                        return v;
                    }
                }
                ok = false;  // more than 5 bytes
                return 0;
            }
            int32_t zigzag() {
                uint32_t v = varint();
                return int32_t(v >> 1) ^ -int32_t(v & 1);
            }
        };
    }

    Status decodeLine(const char* line, Frame& frame) {
        frame.instrs.clear();
        frame.bytes.clear();
        if (!line || line[0] != LineMarker) {
            return Status::NotFrame;
        }
        const char* text = line + 1;
        size_t      len  = strlen(text);
        if (len > ((MaxFrame + 2) / 3) * 4) {
            return Status::TooLong;
        }
        if (!base64Decode(text, len, frame.bytes)) {
            return Status::BadBase64;
        }
        auto& b = frame.bytes;
        if (b.size() < 5) {  // version, seq(2), crc(2)
            return Status::TooShort;
        }
        if (b.size() > MaxFrame) {
            return Status::TooLong;
        }
        size_t   body = b.size() - 2;
        uint16_t want = uint16_t(b[body] | (b[body + 1] << 8));
        if (crc16(b.data(), body) != want) {
            return Status::BadCrc;
        }
        frame.version = b[0];
        if (frame.version != Version) {
            return Status::BadVersion;
        }
        frame.seq = uint16_t(b[1] | (b[2] << 8));

        Reader r { b.data() + 3, b.data() + body };
        while (r.p < r.end) {
            Instr in;
            in.op = Op(r.u8());
            switch (in.op) {
                case Op::Nop:
                case Op::Sync:
                    break;
                case Op::Feed:
                case Op::Power:
                case Op::Dwell:
                    in.a = int32_t(r.varint());
                    if (in.a < 0) {
                        return Status::BadValue;
                    }
                    break;
                case Op::RapidRel:
                case Op::LineRel:
                case Op::RapidAbs:
                case Op::LineAbs:
                    in.a = r.zigzag();
                    in.b = r.zigzag();
                    break;
                case Op::LineRelP:
                    in.a = r.zigzag();
                    in.b = r.zigzag();
                    in.c = int32_t(r.varint());
                    break;
                case Op::RasterMap:
                    in.a = int32_t(r.varint());
                    in.b = int32_t(r.varint());
                    if (r.ok && (in.a < 0 || in.b < in.a)) {
                        return Status::BadValue;
                    }
                    break;
                case Op::Raster8:
                case Op::Raster1:
                case Op::RasterRle: {
                    in.flags = r.u8();
                    in.a     = int32_t(r.varint());  // pitch
                    in.b     = int32_t(r.varint());  // pixels, or runs for RLE
                    if (!r.ok) {
                        return Status::Truncated;
                    }
                    if ((in.flags & ~(RasterReverse | RasterAxisY)) || in.a <= 0 || in.b <= 0) {
                        return Status::BadValue;
                    }
                    in.data = r.p;
                    if (in.op == Op::Raster8) {
                        in.length = uint32_t(in.b);
                        if (size_t(r.end - r.p) < in.length) {
                            return Status::Truncated;
                        }
                        r.p += in.length;
                    } else if (in.op == Op::Raster1) {
                        in.length    = uint32_t(in.b);
                        size_t bytes = (in.length + 7) / 8;
                        if (size_t(r.end - r.p) < bytes) {
                            return Status::Truncated;
                        }
                        r.p += bytes;
                    } else {
                        uint32_t total = 0;
                        for (int32_t i = 0; i < in.b && r.ok; i++) {
                            uint32_t n = r.varint();
                            r.u8();
                            if (n == 0) {
                                return Status::BadValue;
                            }
                            total += n;
                        }
                        in.length = total;
                    }
                    break;
                }
                case Op::Laser:
                    in.a = r.u8();
                    if (r.ok && in.a != 3 && in.a != 4 && in.a != 5) {
                        return Status::BadValue;
                    }
                    break;
                case Op::Air:
                    in.a = r.u8();
                    if (r.ok && in.a != 8 && in.a != 9) {
                        return Status::BadValue;
                    }
                    break;
                default:
                    return Status::UnknownOp;
            }
            if (!r.ok) {
                return Status::Truncated;
            }
            frame.instrs.push_back(in);
        }
        return Status::Ok;
    }
}
