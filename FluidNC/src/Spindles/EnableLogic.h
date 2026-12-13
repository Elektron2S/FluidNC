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
    //  duty              - the PWM duty (device speed) that is being output now
    //  programmed_s_zero - true if the commanded S is 0.  Only meaningful when
    //                      check_programmed_s is true (setState path, where S was
    //                      just applied).  The step ISR path passes false because
    //                      the planner may already have prepared later segments,
    //                      so only the per-segment duty is authoritative there.
    inline bool pwmEnableLevel(bool run, bool disable_with_s0, uint32_t duty, bool programmed_s_zero, bool check_programmed_s) {
        if (!run) {
            return false;
        }
        if (disable_with_s0 && (duty == 0 || (check_programmed_s && programmed_s_zero))) {
            return false;
        }
        return true;
    }
}
