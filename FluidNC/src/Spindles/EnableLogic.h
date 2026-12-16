// Copyright (c) 2026 - Raul Trombin
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

// Pure decision logic for the enable pin of PWM-style spindles (PWM, Laser).
// Header-only and free of FluidNC/Arduino includes so it can be unit tested on
// the host.  Used by PWM::update_enable(), which may run in the step ISR.

#pragma once

#include <cstdint>

namespace Spindles {
    // Returns true when the enable pin should be asserted.
    //
    //  run               - the spindle state is not Disable (M3/M4, not M5)
    //  disable_with_s0   - the disable_with_s0 config item
    //  duty              - the PWM duty (device speed) requested for this segment/state
    //  programmed_s_zero - true if the commanded S is 0.  Only meaningful when
    //                      check_programmed_s is true (setState path, where S was
    //                      just applied).  The step ISR path passes false because
    //                      the planner may already have prepared later segments,
    //                      so only the per-segment duty is authoritative there.
    //  fixed_pwm         - M2 Nano style fixed-PWM mode (output_pin / IN holds the
    //                      power level while enable_pin / L rapidly gates the beam).
    //                      Always gates enable on duty != 0 when true.
    inline bool pwmEnableLevel(bool     run,
                               bool     disable_with_s0,
                               uint32_t duty,
                               bool     programmed_s_zero,
                               bool     check_programmed_s,
                               bool     fixed_pwm = false) {
        if (!run) {
            return false;
        }
        if ((disable_with_s0 || fixed_pwm) && (duty == 0 || (check_programmed_s && programmed_s_zero))) {
            return false;
        }
        return true;
    }

    // Returns the PWM duty to write to output_pin (IN).
    //
    // When fixed_pwm is active and the spindle is running (M3/M4), a zero-duty
    // request (rapids, blank raster gaps, overscan, S0 moves, end-of-motion stop)
    // keeps current_duty on output_pin so the PSU's IN filter stays charged while
    // enable_pin (L) cuts the beam.  When run is false (M5 / stop / alarm),
    // requested_duty is always applied.
    inline uint32_t pwmOutputDuty(bool run, bool fixed_pwm, uint32_t requested_duty, uint32_t current_duty) {
        if (fixed_pwm && run && requested_duty == 0) {
            return current_duty;
        }
        return requested_duty;
    }
}
