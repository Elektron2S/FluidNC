// Copyright (c) 2026 - Raul Trombin
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

// Single-block, step-ISR bitmap rastering for FLB (M2 Nano high-speed rastering).
//
// Header-only and free of FluidNC/Arduino/FreeRTOS includes so it can be unit
// tested on the host.  A 1-bit or single-power raster op is packed into a fixed
// ring buffer of MSB-first bitmaps (`RasterPool`) and attached to a single
// planner block.  The step ISR advances `RasterStepper` by one physical motor
// step at a time using exact integer Bresenham math (no floats, no division)
// and toggles the laser (L enable pin in fixed_pwm mode) only when the pixel
// bit changes.

#pragma once

#include "BytecodeDecoder.h"

#include <cstddef>
#include <cstdint>
#include <cstring>

#ifndef IRAM_ATTR
#    define IRAM_ATTR
#endif

namespace Bytecode {
    constexpr size_t   RasterPoolSlots    = 32;
    constexpr uint32_t RasterSlotMaxBytes = 256;                     // 2048 pixels per slot (~8 KB total, lazily allocated)
    constexpr uint32_t RasterSlotMaxPixels = RasterSlotMaxBytes * 8; // > max pixels in a 189-byte Raster1 frame (1440)

    struct RasterSlot {
        volatile bool in_use      = false;
        uint32_t      pixel_count = 0;
        uint8_t       bits[RasterSlotMaxBytes];
    };

    class RasterPool {
    public:
        ~RasterPool() { delete[] _slots; }

        bool ensureAllocated() {
            if (!_slots) {
                _slots = new RasterSlot[RasterPoolSlots]();
            }
            return _slots != nullptr;
        }

        // Attempts to claim the next free slot.  Returns 1-based slot ID
        // (1..RasterPoolSlots) or 0 if all slots are currently in use.
        // 1-based IDs mean zero-initialized planner/stepper structs always
        // have raster_slot == 0 (no raster).
        uint8_t tryAcquire() {
            if (!ensureAllocated()) {
                return 0;
            }
            for (size_t i = 0; i < RasterPoolSlots; i++) {
                size_t idx = (_next + i) % RasterPoolSlots;
                if (!_slots[idx].in_use) {
                    _slots[idx].in_use      = true;
                    _slots[idx].pixel_count = 0;
                    _next                   = (idx + 1) % RasterPoolSlots;
                    return uint8_t(idx + 1);
                }
            }
            return 0;
        }

        inline IRAM_ATTR RasterSlot* slot(uint8_t id) {
            if (!_slots || id == 0 || id > RasterPoolSlots) {
                return nullptr;
            }
            return &_slots[id - 1];
        }

        inline IRAM_ATTR void release(uint8_t id) {
            if (_slots && id > 0 && id <= RasterPoolSlots) {
                _slots[id - 1].in_use = false;
            }
        }

        // Safe only when steppers are stopped (e.g. Stepper::reset()).
        void reset() {
            if (!_slots) {
                return;
            }
            for (size_t i = 0; i < RasterPoolSlots; i++) {
                _slots[i].in_use = false;
            }
            _next = 0;
        }

    private:
        RasterSlot* _slots = nullptr;
        size_t      _next  = 0;
    };

    // Global pool shared between BytecodeExec (protocol task) and Stepper (ISR).
    inline RasterPool& rasterPool() {
        static RasterPool pool;
        return pool;
    }

    // Exact integer step-to-pixel tracker for the step ISR.
    // Maps motor step k (0..total_steps-1) to pixel floor(k * pixel_count / total_steps)
    // with zero division, zero floats, and zero cumulative drift.
    struct RasterStepper {
        const uint8_t* bits        = nullptr;
        uint32_t       pixel_count = 0;
        uint32_t       total_steps = 0;
        uint32_t       pixel       = 0;
        uint32_t       accum       = 0;
        bool           active      = false;
        bool           last_on     = false;

        inline IRAM_ATTR void clear() {
            bits        = nullptr;
            pixel_count = 0;
            total_steps = 0;
            pixel       = 0;
            accum       = 0;
            active      = false;
            last_on     = false;
        }

        inline IRAM_ATTR bool bitAt(uint32_t idx) const {
            return ((bits[idx >> 3] >> (7 - (idx & 7))) & 1u) != 0;
        }

        // Starts a new raster block and returns pixel 0's fire state.
        inline IRAM_ATTR bool start(const uint8_t* bitmap, uint32_t pixels, uint32_t steps) {
            if (!bitmap || pixels == 0 || steps == 0) {
                clear();
                return false;
            }
            bits        = bitmap;
            pixel_count = pixels;
            total_steps = steps;
            pixel       = 0;
            accum       = 0;
            active      = true;
            last_on     = bitAt(0);
            return last_on;
        }

        // Advances by one physical motor step.  Returns true iff the fire state changed.
        inline IRAM_ATTR bool onStep(bool& new_on) {
            if (!active) {
                return false;
            }
            accum += pixel_count;
            while (accum >= total_steps) {
                accum -= total_steps;
                pixel++;
            }
            bool on = (pixel < pixel_count) ? bitAt(pixel) : false;
            if (on != last_on) {
                last_on = on;
                new_on  = on;
                return true;
            }
            return false;
        }
    };

    // Checks whether a raster instruction uses at most one distinct nonzero S power
    // (1-bit Raster1, or binary/single-power Raster8 / RasterRle).  If so, returns
    // true and sets outS to that power (or 0 if the entire op is blank).  Returns
    // false for multi-level grayscale ops that need per-run power changes.
    inline bool singlePowerRasterS(const Instr& in, int32_t sMin, int32_t sMax, int32_t& outS) {
        auto map = [&](uint8_t v) -> int32_t {
            if (v == 0) {
                return 0;
            }
            return sMin + int32_t(((int64_t)(sMax - sMin) * (v - 1) + 127) / 254);
        };
        int32_t found = 0;
        switch (in.op) {
            case Op::Raster1: {
                bool any = false;
                for (uint32_t i = 0; i < in.length; i++) {
                    if ((in.data[i >> 3] >> (7 - (i & 7))) & 1u) {
                        any = true;
                        break;
                    }
                }
                outS = any ? sMax : 0;
                return true;
            }
            case Op::Raster8:
                for (uint32_t i = 0; i < in.length; i++) {
                    int32_t s = map(in.data[i]);
                    if (s == 0) {
                        continue;
                    }
                    if (found == 0) {
                        found = s;
                    } else if (found != s) {
                        return false;
                    }
                }
                outS = found;
                return true;
            case Op::RasterRle: {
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
                    uint8_t v = *p++;
                    if (len == 0 || v == 0) {
                        continue;
                    }
                    int32_t s = map(v);
                    if (s == 0) {
                        continue;
                    }
                    if (found == 0) {
                        found = s;
                    } else if (found != s) {
                        return false;
                    }
                }
                outS = found;
                return true;
            }
            default:
                return false;
        }
    }

    // Packs any single-power raster op (Raster1, Raster8, RasterRle) into one or more
    // MSB-first 1-bit bitmap chunks of at most `maxPixels` pixels (<= RasterSlotMaxPixels).
    // Invokes cb(const uint8_t* bits, uint32_t pixelCount) for each chunk; stops early
    // if cb returns false.
    template <typename CB>
    bool forEachRasterBitmapChunk(const Instr& in, uint32_t maxPixels, CB cb) {
        if (maxPixels == 0 || maxPixels > RasterSlotMaxPixels) {
            maxPixels = RasterSlotMaxPixels;
        }
        // Fast path: Raster1 fits directly in one slot (always true for <= 189-byte FLB frames).
        if (in.op == Op::Raster1 && in.length <= maxPixels) {
            return cb(in.data, in.length);
        }

        uint8_t  buf[RasterSlotMaxBytes];
        uint32_t count = 0;
        memset(buf, 0, sizeof(buf));

        auto flush = [&]() -> bool {
            if (count == 0) {
                return true;
            }
            bool ok = cb(buf, count);
            count   = 0;
            memset(buf, 0, sizeof(buf));
            return ok;
        };

        auto pushBit = [&](bool on) -> bool {
            if (on) {
                buf[count >> 3] |= uint8_t(1u << (7 - (count & 7)));
            }
            count++;
            if (count == maxPixels) {
                return flush();
            }
            return true;
        };

        switch (in.op) {
            case Op::Raster1:
                for (uint32_t i = 0; i < in.length; i++) {
                    bool on = ((in.data[i >> 3] >> (7 - (i & 7))) & 1u) != 0;
                    if (!pushBit(on)) {
                        return false;
                    }
                }
                break;
            case Op::Raster8:
                for (uint32_t i = 0; i < in.length; i++) {
                    if (!pushBit(in.data[i] != 0)) {
                        return false;
                    }
                }
                break;
            case Op::RasterRle: {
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
                    bool on = (*p++) != 0;
                    for (uint32_t i = 0; i < len; i++) {
                        if (!pushBit(on)) {
                            return false;
                        }
                    }
                }
                break;
            }
            default:
                return false;
        }
        return flush();
    }
}
