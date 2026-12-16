// Copyright (c) 2026 - Raul Trombin
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

// FluidNC Laser Bytecode (FLB) - executor.
//
// Runs on the protocol task, called from execute_line() for lines starting
// with Bytecode::LineMarker when "laser_bytecode: true" is set in config.yaml.
// Each op is turned straight into planner blocks with mc_linear(), using the
// same plan_line_data_t fields that the G1/G0 path in GCode.cpp fills in, so
// laser power (M3/M4), soft limits, feed hold, overrides and status reports
// behave exactly as they do for G-code.  gc_state (position, feed, S) is kept
// in sync so G-code and bytecode lines can be freely interleaved.

#include "Bytecode/BytecodeExec.h"
#include "Bytecode/BytecodeDecoder.h"
#include "Bytecode/RasterStream.h"

#include "GCode.h"
#include "MotionControl.h"
#include "Planner.h"
#include "Protocol.h"
#include "System.h"
#include "State.h"
#include "Logging.h"
#include "Machine/MachineConfig.h"
#include "Spindles/Spindle.h"

#include <cstring>

namespace Bytecode {
    static int32_t lastSeq = -1;
    static int32_t rasterSMin = 0;
    static int32_t rasterSMax = 1000;

    bool enabled() { return config && config->_laserBytecode; }

    static Error runGcode(const char* text, Channel& channel) {
        char buf[16];
        strncpy(buf, text, sizeof(buf) - 1);
        buf[sizeof(buf) - 1] = '\0';
        return gc_execute_line(buf, channel);
    }

    // Plan one straight move to target (machine coordinates, mm) for X/Y.
    // If rasterSlot is non-zero (1-based RasterPool ID), the step ISR toggles the
    // laser per motor step according to that slot's 1-bit bitmap and releases it
    // when the block completes.
    static Error move(float x, float y, bool rapid, float sValue, uint8_t rasterSlot = 0) {
        float target[MAX_N_AXIS];
        copyAxes(target, gc_state.position);
        target[X_AXIS] = x;
        target[Y_AXIS] = y;

        if (!state_is(State::CheckMode)) {
            plan_line_data_t pl;
            memset(&pl, 0, sizeof(pl));
            pl.line_number = gc_state.line_number;
            pl.spindle     = gc_state.modal.spindle;
            pl.coolant     = gc_state.modal.coolant;
            pl.raster_slot = rasterSlot;
            if (rapid) {
                pl.motion.rapidMotion = 1;
                pl.spindle_speed      = 0;  // laser off on rapids, as for G0 in laser mode
            } else {
                if (gc_state.feed_rate <= 0) {
                    if (rasterSlot != 0) {
                        rasterPool().release(rasterSlot);
                    }
                    return Error::GcodeUndefinedFeedRate;
                }
                pl.feed_rate     = gc_state.feed_rate;
                pl.spindle_speed = sValue;
            }
            bool ok = mc_linear(target, &pl, gc_state.position);
            if (pl.raster_slot != 0) {
                // mc_linear failed, aborted, or dropped a zero-step block before buffering
                rasterPool().release(pl.raster_slot);
                pl.raster_slot = 0;
            }
            if (!ok) {
                // invalid_line() has already raised the soft-limit alarm, if any
                return sys.abort() ? Error::Reset : Error::SoftLimitError;
            }
            if (sys.abort()) {
                return Error::Reset;
            }
        } else if (rasterSlot != 0) {
            rasterPool().release(rasterSlot);
        }
        copyAxes(gc_state.position, target);
        return Error::Ok;
    }

    static float workToMachine(int32_t um, axis_t axis) {
        return um / 1000.0f + gc_state.coord_system[axis] + gc_state.coord_offset[axis] + gc_state.tool_length_offset[axis];
    }

    static Error raster(const Instr& in) {
        int   axis  = (in.flags & RasterAxisY) ? Y_AXIS : X_AXIS;
        float pitch = in.a / 1000.0f * ((in.flags & RasterReverse) ? -1.0f : 1.0f);

        // Single-block step-ISR bitmap path for 1-bit Raster1 and single-power
        // Raster8 / RasterRle ops: one planner block per chunk instead of one
        // per pixel run, so high-speed rastering isn't bounded by planner_blocks.
        int32_t singleS = 0;
        if (singlePowerRasterS(in, rasterSMin, rasterSMax, singleS)) {
            if (singleS == 0) {
                float x = gc_state.position[X_AXIS];
                float y = gc_state.position[Y_AXIS];
                if (axis == X_AXIS) {
                    x += pitch * in.length;
                } else {
                    y += pitch * in.length;
                }
                return move(x, y, false, 0.0f);
            }

            Error err = Error::Ok;
            forEachRasterBitmapChunk(in, RasterSlotMaxPixels, [&](const uint8_t* bits, uint32_t pixels) -> bool {
                float x = gc_state.position[X_AXIS];
                float y = gc_state.position[Y_AXIS];
                if (axis == X_AXIS) {
                    x += pitch * pixels;
                } else {
                    y += pitch * pixels;
                }

                uint8_t slotId = 0;
                if (!state_is(State::CheckMode)) {
                    // Wait for a free bitmap slot if planner_blocks exceeds RasterPoolSlots.
                    while ((slotId = rasterPool().tryAcquire()) == 0) {
                        if (sys.abort()) {
                            err = Error::Reset;
                            return false;
                        }
                        protocol_auto_cycle_start();
                        protocol_execute_realtime();
                    }
                    auto* slot        = rasterPool().slot(slotId);
                    slot->pixel_count = pixels;
                    memcpy(slot->bits, bits, (pixels + 7) / 8);
                }

                err = move(x, y, false, float(singleS), slotId);
                return err == Error::Ok;
            });
            return err;
        }

        // Multi-level grayscale fallback: one planner block per equal-power run.
        Error err = Error::Ok;
        rasterRuns(in, rasterSMin, rasterSMax, [&](uint32_t pixels, int32_t s) {
            if (err != Error::Ok) {
                return;
            }
            float x = gc_state.position[X_AXIS];
            float y = gc_state.position[Y_AXIS];
            if (axis == X_AXIS) {
                x += pitch * pixels;
            } else {
                y += pitch * pixels;
            }
            // Blank runs are fed (not rapid) so the scan keeps constant speed.
            err = move(x, y, false, float(s));
        });
        return err;
    }

    Error execute(const char* line, Channel& channel) {
        if (!enabled()) {
            return Error::GcodeUnsupportedCommand;
        }
        Frame  frame;
        Status st = decodeLine(line, frame);
        if (st != Status::Ok) {
            log_error_to(channel, "Bytecode frame rejected: " << statusString(st));
            return Error::InvalidStatement;
        }
        if (int32_t(frame.seq) == lastSeq) {
            log_debug("Bytecode frame " << frame.seq << " repeated; skipped");
            return Error::Ok;
        }
        if (!spindle || !spindle->isRateAdjusted()) {
            log_error_to(channel, "Bytecode needs a laser spindle");
            return Error::SettingDisabledLaser;
        }
        lastSeq = frame.seq;

        for (const Instr& in : frame.instrs) {
            Error err = Error::Ok;
            switch (in.op) {
                case Op::Nop:
                    break;
                case Op::Feed:
                    gc_state.feed_rate = float(in.a);
                    break;
                case Op::Power:
                    gc_state.spindle_speed = float(in.a);
                    if (in.a > 0 && !state_is(State::CheckMode) && spindle && spindle->isFixedPwm() &&
                        plan_get_current_block() == nullptr) {
                        spindle->prechargePwm(uint32_t(in.a));
                    }
                    break;
                case Op::RapidRel:
                    err = move(gc_state.position[X_AXIS] + in.a / 1000.0f, gc_state.position[Y_AXIS] + in.b / 1000.0f, true, 0);
                    break;
                case Op::LineRel:
                    err = move(gc_state.position[X_AXIS] + in.a / 1000.0f,
                               gc_state.position[Y_AXIS] + in.b / 1000.0f,
                               false,
                               gc_state.spindle_speed);
                    break;
                case Op::LineRelP:
                    gc_state.spindle_speed = float(in.c);
                    err                    = move(gc_state.position[X_AXIS] + in.a / 1000.0f,
                               gc_state.position[Y_AXIS] + in.b / 1000.0f,
                               false,
                               gc_state.spindle_speed);
                    break;
                case Op::RapidAbs:
                    err = move(workToMachine(in.a, X_AXIS), workToMachine(in.b, Y_AXIS), true, 0);
                    break;
                case Op::LineAbs:
                    err = move(workToMachine(in.a, X_AXIS), workToMachine(in.b, Y_AXIS), false, gc_state.spindle_speed);
                    break;
                case Op::RasterMap:
                    rasterSMin = in.a;
                    rasterSMax = in.b;
                    if (in.b > 0 && !state_is(State::CheckMode) && spindle && spindle->isFixedPwm() &&
                        plan_get_current_block() == nullptr) {
                        spindle->prechargePwm(uint32_t(in.b));
                    }
                    break;
                case Op::Raster8:
                case Op::Raster1:
                case Op::RasterRle:
                    err = raster(in);
                    break;
                case Op::Laser:
                    err = runGcode(in.a == 3 ? "M3" : in.a == 4 ? "M4" : "M5", channel);
                    break;
                case Op::Air:
                    err = runGcode(in.a == 8 ? "M8" : "M9", channel);
                    break;
                case Op::Dwell:
                    if (!state_is(State::CheckMode)) {
                        protocol_buffer_synchronize();
                        mc_dwell(in.a);
                    }
                    break;
                case Op::Sync:
                    protocol_buffer_synchronize();
                    break;
            }
            if (err != Error::Ok) {
                if (err != Error::Reset) {
                    log_error_to(channel, "Bytecode frame " << frame.seq << " failed: " << errorString(err));
                }
                lastSeq = -1;  // a partially executed frame must not be silently skipped on resend
                return err;
            }
            if (sys.abort()) {
                lastSeq = -1;
                return Error::Reset;
            }
        }
        return Error::Ok;
    }
}
