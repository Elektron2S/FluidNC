// Unit tests for the FluidNC Laser Bytecode (FLB) frame decoder.
// Golden lines come from tools/flb_encode.py --example, so these also
// cross-check the Python reference encoder against the firmware decoder.

#include <gtest/gtest.h>
#include "../../src/Bytecode/BytecodeDecoder.h"

#include <string>
#include <utility>
#include <vector>

using namespace Bytecode;

namespace {
    std::vector<std::pair<uint32_t, int32_t>> runs(const Instr& in, int32_t smin, int32_t smax) {
        std::vector<std::pair<uint32_t, int32_t>> r;
        rasterRuns(in, smin, smax, [&](uint32_t n, int32_t s) { r.emplace_back(n, s); });
        return r;
    }

    std::string encodeLine(std::vector<uint8_t> body) {
        uint16_t c = crc16(body.data(), body.size());
        body.push_back(uint8_t(c));
        body.push_back(uint8_t(c >> 8));
        static const char* tbl = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        std::string        out = ">";
        size_t             i   = 0;
        for (; i + 2 < body.size(); i += 3) {
            uint32_t v = (body[i] << 16) | (body[i + 1] << 8) | body[i + 2];
            out += tbl[v >> 18];
            out += tbl[(v >> 12) & 63];
            out += tbl[(v >> 6) & 63];
            out += tbl[v & 63];
        }
        if (body.size() - i == 1) {
            uint32_t v = body[i] << 16;
            out += tbl[v >> 18];
            out += tbl[(v >> 12) & 63];
        } else if (body.size() - i == 2) {
            uint32_t v = (body[i] << 16) | (body[i + 1] << 8);
            out += tbl[v >> 18];
            out += tbl[(v >> 12) & 63];
            out += tbl[(v >> 6) & 63];
        }
        return out;
    }
}

TEST(Bytecode, Crc16CcittFalse) {
    const char* s = "123456789";
    EXPECT_EQ(crc16(reinterpret_cast<const uint8_t*>(s), 9), 0x29B1);
}

TEST(Bytecode, Base64) {
    std::vector<uint8_t> out;
    EXPECT_TRUE(base64Decode("AQID", 4, out));
    EXPECT_EQ(out, (std::vector<uint8_t> { 1, 2, 3 }));
    EXPECT_TRUE(base64Decode("AQI=", 4, out));
    EXPECT_EQ(out, (std::vector<uint8_t> { 1, 2 }));
    EXPECT_TRUE(base64Decode("AQI", 3, out));  // padding optional
    EXPECT_EQ(out, (std::vector<uint8_t> { 1, 2 }));
    EXPECT_FALSE(base64Decode("A", 1, out));
    EXPECT_FALSE(base64Decode("AQ?D", 4, out));
    EXPECT_FALSE(base64Decode("AQJ=", 4, out));  // non-canonical trailing bits
}

TEST(Bytecode, GoldenVectorLine) {
    Frame f;
    ASSERT_EQ(decodeLine(">AQEAAdgEAqAGBKCcAQBsAQ==", f), Status::Ok);
    EXPECT_EQ(f.seq, 1);
    ASSERT_EQ(f.instrs.size(), 3u);
    EXPECT_EQ(f.instrs[0].op, Op::Feed);
    EXPECT_EQ(f.instrs[0].a, 600);
    EXPECT_EQ(f.instrs[1].op, Op::Power);
    EXPECT_EQ(f.instrs[1].a, 800);
    EXPECT_EQ(f.instrs[2].op, Op::LineRel);
    EXPECT_EQ(f.instrs[2].a, 10000);
    EXPECT_EQ(f.instrs[2].b, 0);
}

TEST(Bytecode, GoldenVectorRapidAbs) {
    Frame f;
    ASSERT_EQ(decodeLine(">AQIABqCcAcC4AhJC", f), Status::Ok);
    EXPECT_EQ(f.seq, 2);
    ASSERT_EQ(f.instrs.size(), 1u);
    EXPECT_EQ(f.instrs[0].op, Op::RapidAbs);
    EXPECT_EQ(f.instrs[0].a, 10000);
    EXPECT_EQ(f.instrs[0].b, 20000);
}

TEST(Bytecode, GoldenVectorRaster8) {
    Frame f;
    ASSERT_EQ(decodeLine(">AQMACADoBwkAZAQA/4D/SmE=", f), Status::Ok);
    ASSERT_EQ(f.instrs.size(), 2u);
    EXPECT_EQ(f.instrs[0].op, Op::RasterMap);
    EXPECT_EQ(f.instrs[0].b, 1000);
    const Instr& r = f.instrs[1];
    EXPECT_EQ(r.op, Op::Raster8);
    EXPECT_EQ(r.a, 100);  // pitch um
    EXPECT_EQ(r.length, 4u);
    auto rr = runs(r, 0, 1000);
    ASSERT_EQ(rr.size(), 4u);
    EXPECT_EQ(rr[0], (std::pair<uint32_t, int32_t>(1, 0)));
    EXPECT_EQ(rr[1], (std::pair<uint32_t, int32_t>(1, 1000)));
    EXPECT_EQ(rr[2].second, 500);  // 128 -> (1000*127+127)/254
    EXPECT_EQ(rr[3], (std::pair<uint32_t, int32_t>(1, 1000)));
}

TEST(Bytecode, GoldenVectorRaster1MergesRuns) {
    Frame f;
    ASSERT_EQ(decodeLine(">AQQACgFkEPCqTgc=", f), Status::Ok);
    ASSERT_EQ(f.instrs.size(), 1u);
    const Instr& r = f.instrs[0];
    EXPECT_EQ(r.op, Op::Raster1);
    EXPECT_EQ(r.flags, RasterReverse);
    EXPECT_EQ(r.length, 16u);
    auto rr = runs(r, 0, 700);
    // 1111 0000 1010 1010
    std::vector<std::pair<uint32_t, int32_t>> want = { { 4, 700 }, { 4, 0 },   { 1, 700 }, { 1, 0 }, { 1, 700 }, { 1, 0 },
                                                       { 1, 700 }, { 1, 0 }, { 1, 700 }, { 1, 0 } };
    EXPECT_EQ(rr, want);
}

TEST(Bytecode, GoldenVectorRle) {
    Frame f;
    ASSERT_EQ(decodeLine(">AQUACwBQAwMACv8CAOaE", f), Status::Ok);
    const Instr& r = f.instrs[0];
    EXPECT_EQ(r.op, Op::RasterRle);
    EXPECT_EQ(r.a, 80);
    EXPECT_EQ(r.b, 3);
    EXPECT_EQ(r.length, 15u);
    auto                                      rr   = runs(r, 100, 900);
    std::vector<std::pair<uint32_t, int32_t>> want = { { 3, 0 }, { 10, 900 }, { 2, 0 } };
    EXPECT_EQ(rr, want);
}

TEST(Bytecode, GoldenVectorLaserAir) {
    Frame f;
    ASSERT_EQ(decodeLine(">AQYADAQNCOig", f), Status::Ok);
    ASSERT_EQ(f.instrs.size(), 2u);
    EXPECT_EQ(f.instrs[0].op, Op::Laser);
    EXPECT_EQ(f.instrs[0].a, 4);
    EXPECT_EQ(f.instrs[1].op, Op::Air);
    EXPECT_EQ(f.instrs[1].a, 8);
}

TEST(Bytecode, RejectsCorruption) {
    Frame f;
    EXPECT_EQ(decodeLine("G1 X10", f), Status::NotFrame);
    EXPECT_EQ(decodeLine(">AQEAAdgEAqAGBKCcAQBsAg==", f), Status::BadCrc);  // last CRC byte flipped
    EXPECT_EQ(decodeLine(">AQEAAdgEAqAGBKCcAQBsA", f), Status::BadBase64);
    EXPECT_EQ(decodeLine(">AQID", f), Status::TooShort);
    std::string tooLong(">");
    tooLong += std::string(300, 'A');
    EXPECT_EQ(decodeLine(tooLong.c_str(), f), Status::TooLong);
}

TEST(Bytecode, RejectsBadOps) {
    Frame f;
    EXPECT_EQ(decodeLine(encodeLine({ 2, 0, 0 }).c_str(), f), Status::BadVersion);
    EXPECT_EQ(decodeLine(encodeLine({ 1, 0, 0, 0x7f }).c_str(), f), Status::UnknownOp);
    EXPECT_EQ(decodeLine(encodeLine({ 1, 0, 0, 0x0C, 7 }).c_str(), f), Status::BadValue);          // M7 laser
    EXPECT_EQ(decodeLine(encodeLine({ 1, 0, 0, 0x09, 0, 100, 4, 1, 2 }).c_str(), f), Status::Truncated);  // 4 px, 2 sent
    EXPECT_EQ(decodeLine(encodeLine({ 1, 0, 0, 0x03, 0x80 }).c_str(), f), Status::Truncated);     // varint cut
    EXPECT_EQ(decodeLine(encodeLine({ 1, 0, 0, 0x09, 0x10, 100, 1, 1 }).c_str(), f), Status::BadValue);  // bad flags
    EXPECT_EQ(decodeLine(encodeLine({ 1, 0, 0, 0x08, 10, 5 }).c_str(), f), Status::BadValue);     // Smax < Smin
    EXPECT_EQ(decodeLine(encodeLine({ 1, 0, 0, 0x0B, 0, 100, 1, 0, 9 }).c_str(), f), Status::BadValue);  // zero-length run
}

TEST(Bytecode, NegativeZigzagDeltas) {
    Frame f;
    // RapidRel dx=-1 um (zz 1), dy=-1000 um (zz 1999 = cf 0f)
    ASSERT_EQ(decodeLine(encodeLine({ 1, 5, 0, 0x03, 0x01, 0xcf, 0x0f }).c_str(), f), Status::Ok);
    EXPECT_EQ(f.seq, 5);
    EXPECT_EQ(f.instrs[0].a, -1);
    EXPECT_EQ(f.instrs[0].b, -1000);
}

TEST(Bytecode, RasterMapEndpoints) {
    uint8_t px[] = { 0, 1, 255 };
    Instr   in;
    in.op     = Op::Raster8;
    in.data   = px;
    in.length = 3;
    auto rr   = runs(in, 200, 800);
    ASSERT_EQ(rr.size(), 3u);
    EXPECT_EQ(rr[0].second, 0);
    EXPECT_EQ(rr[1].second, 200);
    EXPECT_EQ(rr[2].second, 800);
}

namespace {
    // What Channel::lineComplete() delivers: at most maxLine - 1 = 254 characters,
    // anything beyond is silently dropped (Channel.cpp).
    std::string throughLineBuffer(std::string line) {
        if (line.size() > 254) {
            line.resize(254);
        }
        return line;
    }

    // Frame of exactly total bytes: NOPs between header and CRC.
    std::string nopFrame(size_t total, uint16_t seq) {
        std::vector<uint8_t> body = { 1, uint8_t(seq), uint8_t(seq >> 8) };
        body.resize(total - 2, 0x00);
        return encodeLine(body);
    }
}

TEST(Bytecode, MaxLineFrameFitsLineBuffer) {
    Frame f;
    std::string line = nopFrame(189, 7);  // largest frame that fits a line
    EXPECT_EQ(line.size(), 253u);
    EXPECT_EQ(throughLineBuffer(line), line);
    ASSERT_EQ(decodeLine(line.c_str(), f), Status::Ok);
    EXPECT_EQ(f.bytes.size(), 189u);
    EXPECT_EQ(f.instrs.size(), 184u);
}

TEST(Bytecode, OverLongLineTruncatedByLineBufferIsRejected) {
    Frame f;
    // 190 bytes: 256 base64 chars padded (254 unpadded) -> 255..257-char lines,
    // which the 254-char line buffer cuts down; the remains must not decode.
    std::string unpadded = nopFrame(190, 7);  // test encoder emits no padding
    EXPECT_EQ(unpadded.size(), 255u);
    std::string padded = unpadded + "=";  // 190 = 63*3 + 1 bytes -> two '=' of padding
    padded += "=";
    EXPECT_EQ(padded.size(), 257u);
    for (const std::string& sent : { padded, unpadded }) {
        std::string got = throughLineBuffer(sent);
        EXPECT_LT(got.size(), sent.size());
        Status st = decodeLine(got.c_str(), f);
        EXPECT_EQ(st, Status::BadBase64) << sent;  // 253 base64 chars: length % 4 == 1
        EXPECT_TRUE(f.instrs.empty());
    }
    for (size_t total : { size_t(191), size_t(192) }) {
        std::string got = throughLineBuffer(nopFrame(total, 7));
        EXPECT_NE(decodeLine(got.c_str(), f), Status::Ok) << total;
        EXPECT_TRUE(f.instrs.empty());
    }
}
