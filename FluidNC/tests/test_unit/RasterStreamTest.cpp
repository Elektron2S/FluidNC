#include <gtest/gtest.h>

#include "Bytecode/RasterStream.h"

#include <cstdint>
#include <vector>

using namespace Bytecode;

namespace {
    // Helper: run RasterStepper across `total_steps` physical motor steps
    // (mirroring Stepper::pulse_func: start() sets state before step 0, then
    // onStep() runs after each step) and return the laser state active during
    // each step 0..total_steps-1.
    std::vector<bool> traceSteps(const uint8_t* bits, uint32_t pixels, uint32_t total_steps) {
        RasterStepper rs;
        bool          cur = rs.start(bits, pixels, total_steps);
        std::vector<bool> out;
        out.reserve(total_steps);
        for (uint32_t step = 0; step < total_steps; step++) {
            out.push_back(cur);
            bool next = cur;
            if (rs.onStep(next)) {
                cur = next;
            }
        }
        return out;
    }

    // Helper: encode a RasterRle payload into a byte vector and populate Instr.
    Instr makeRleInstr(const std::vector<std::pair<uint32_t, uint8_t>>& runs,
                       std::vector<uint8_t>&                            storage,
                       int32_t                                          pitch_um = 100,
                       uint8_t                                          flags    = 0) {
        storage.clear();
        uint32_t total = 0;
        for (auto [len, val] : runs) {
            total += len;
            uint32_t n = len;
            while (n >= 0x80) {
                storage.push_back(uint8_t((n & 0x7f) | 0x80));
                n >>= 7;
            }
            storage.push_back(uint8_t(n));
            storage.push_back(val);
        }
        Instr in {};
        in.op     = Op::RasterRle;
        in.flags  = flags;
        in.a      = pitch_um;
        in.b      = int32_t(runs.size());
        in.data   = storage.data();
        in.length = total;
        return in;
    }
}

TEST(RasterStream, ExactIntegerStepsPerPixel) {
    // 4 pixels: 1 0 1 0 (0b10100000 = 0xA0), 8 steps (2 steps/pixel)
    const uint8_t bits[] = { 0xA0 };
    auto          tr     = traceSteps(bits, 4, 8);
    std::vector<bool> expected = { true, true, false, false, true, true, false, false };
    EXPECT_EQ(tr, expected);
}

TEST(RasterStream, FractionalStepsPerPixelMatchesExactFloor) {
    // 10 pixels across 67 motor steps (6.7 steps/pixel) — must match floor(k * P / S)
    // for every single step with zero cumulative drift.
    const uint8_t bits[] = { 0b10110010, 0b11000000 };
    const uint32_t P = 10, S = 67;
    auto           tr = traceSteps(bits, P, S);
    ASSERT_EQ(tr.size(), S);
    for (uint32_t k = 0; k < S; k++) {
        uint32_t expected_px = (k * P) / S;
        bool     expected_on = ((bits[expected_px >> 3] >> (7 - (expected_px & 7))) & 1u) != 0;
        EXPECT_EQ(tr[k], expected_on) << "mismatch at step " << k << " (pixel " << expected_px << ")";
    }
}

TEST(RasterStream, OneStepPerPixelAndSubStepPixels) {
    // 1:1 (8 pixels in 8 steps)
    const uint8_t bits[] = { 0b11001010 };
    auto          tr1    = traceSteps(bits, 8, 8);
    std::vector<bool> exp1 = { true, true, false, false, true, false, true, false };
    EXPECT_EQ(tr1, exp1);

    // Sub-step: 8 pixels in 4 steps (2 pixels/step: samples pixels 0, 2, 4, 6)
    auto tr2 = traceSteps(bits, 8, 4);
    std::vector<bool> exp2 = { true, false, true, true };
    EXPECT_EQ(tr2, exp2);
}

TEST(RasterStream, TurnsOffAfterFinalStep) {
    // Ends on an ON pixel: after the final step, onStep() must report OFF.
    const uint8_t bits[] = { 0b11110000 };
    RasterStepper rs;
    EXPECT_TRUE(rs.start(bits, 4, 8));
    bool cur = true;
    for (int i = 0; i < 8; i++) {
        bool next = cur;
        if (rs.onStep(next)) {
            cur = next;
        }
    }
    EXPECT_FALSE(cur);
    EXPECT_FALSE(rs.last_on);
}

TEST(RasterStream, SinglePowerDetection) {
    // Raster1 is always single-power (sMax) unless all zero.
    const uint8_t r1_on[]  = { 0x80 };
    const uint8_t r1_off[] = { 0x00 };
    Instr         in1 {};
    in1.op     = Op::Raster1;
    in1.data   = r1_on;
    in1.length = 8;
    int32_t s  = -1;
    EXPECT_TRUE(singlePowerRasterS(in1, 0, 800, s));
    EXPECT_EQ(s, 800);

    in1.data = r1_off;
    EXPECT_TRUE(singlePowerRasterS(in1, 0, 800, s));
    EXPECT_EQ(s, 0);

    // Binary Raster8 (0 and 255) -> single power sMax.
    const uint8_t r8_bin[] = { 0, 255, 0, 255 };
    Instr         in8 {};
    in8.op     = Op::Raster8;
    in8.data   = r8_bin;
    in8.length = 4;
    EXPECT_TRUE(singlePowerRasterS(in8, 100, 900, s));
    EXPECT_EQ(s, 900);

    // Grayscale Raster8 (0, 128, 255) -> NOT single power (falls back to multi-block).
    const uint8_t r8_gray[] = { 0, 128, 255 };
    in8.data                = r8_gray;
    in8.length              = 3;
    EXPECT_FALSE(singlePowerRasterS(in8, 0, 1000, s));

    // Binary RasterRle (0 and 255) -> single power sMax.
    std::vector<uint8_t> rle_buf;
    Instr                in_rle = makeRleInstr({ { 10, 0 }, { 5, 255 }, { 20, 0 } }, rle_buf);
    EXPECT_TRUE(singlePowerRasterS(in_rle, 0, 600, s));
    EXPECT_EQ(s, 600);

    // Multi-level RasterRle -> NOT single power.
    Instr in_rle_gray = makeRleInstr({ { 5, 100 }, { 5, 200 } }, rle_buf);
    EXPECT_FALSE(singlePowerRasterS(in_rle_gray, 0, 1000, s));
}

TEST(RasterStream, RleBitmapChunkingPreservesAllPixels) {
    // 3000 pixels (> RasterSlotMaxPixels = 2048): must split into 2048 + 952 chunks
    // with exact bit values preserved across the chunk boundary.
    std::vector<uint8_t> rle_buf;
    Instr                in = makeRleInstr({ { 2047, 0 }, { 3, 255 }, { 950, 0 } }, rle_buf);

    std::vector<uint32_t> chunk_sizes;
    std::vector<bool>     all_bits;
    bool                  ok = forEachRasterBitmapChunk(in, RasterSlotMaxPixels, [&](const uint8_t* bits, uint32_t n) {
        chunk_sizes.push_back(n);
        for (uint32_t i = 0; i < n; i++) {
            all_bits.push_back(((bits[i >> 3] >> (7 - (i & 7))) & 1u) != 0);
        }
        return true;
    });
    ASSERT_TRUE(ok);
    ASSERT_EQ(chunk_sizes.size(), 2u);
    EXPECT_EQ(chunk_sizes[0], 2048u);
    EXPECT_EQ(chunk_sizes[1], 952u);
    ASSERT_EQ(all_bits.size(), 3000u);
    for (uint32_t i = 0; i < 3000; i++) {
        bool expected = (i >= 2047 && i < 2050);
        EXPECT_EQ(all_bits[i], expected) << "bit mismatch at pixel " << i;
    }
}

TEST(RasterStream, PoolAcquireReleaseWrapAndReset) {
    RasterPool           pool;
    std::vector<uint8_t> ids;
    for (size_t i = 0; i < RasterPoolSlots; i++) {
        uint8_t id = pool.tryAcquire();
        ASSERT_NE(id, 0u);
        ids.push_back(id);
    }
    // Pool is now full -> returns 0.
    EXPECT_EQ(pool.tryAcquire(), 0u);

    // Releasing one slot makes it immediately acquirable.
    pool.release(ids[5]);
    uint8_t reused = pool.tryAcquire();
    EXPECT_EQ(reused, ids[5]);

    // Reset frees all slots.
    pool.reset();
    for (size_t i = 0; i < RasterPoolSlots; i++) {
        EXPECT_NE(pool.tryAcquire(), 0u);
    }
}
