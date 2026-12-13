// Unit tests for the PWM/Laser spindle enable-pin decision (disable_with_s0).

#include <gtest/gtest.h>
#include "../../src/Spindles/EnableLogic.h"

using Spindles::pwmEnableLevel;

TEST(PwmEnable, DefaultKeepsEnableWhileRunning) {
    // disable_with_s0 false: enable follows only the run state, as before.
    EXPECT_TRUE(pwmEnableLevel(true, false, 0, true, true));
    EXPECT_TRUE(pwmEnableLevel(true, false, 0, true, false));
    EXPECT_TRUE(pwmEnableLevel(true, false, 500, false, true));
    EXPECT_FALSE(pwmEnableLevel(false, false, 500, false, true));
}

TEST(PwmEnable, DisableWithS0IsrFollowsDuty) {
    // M4 stepper ISR: per-segment duty is authoritative; programmed S is ignored.
    EXPECT_FALSE(pwmEnableLevel(true, true, 0, false, false));  // rapid / blank run
    EXPECT_TRUE(pwmEnableLevel(true, true, 1, true, false));    // burning, stale S ignored
    EXPECT_TRUE(pwmEnableLevel(true, true, 800, false, false));
    EXPECT_FALSE(pwmEnableLevel(false, true, 800, false, false));  // M5 always wins
}

TEST(PwmEnable, DisableWithS0SetStateAlsoChecksProgrammedS) {
    EXPECT_FALSE(pwmEnableLevel(true, true, 0, false, true));  // M4 sets duty 0
    EXPECT_FALSE(pwmEnableLevel(true, true, 128, true, true)); // S0 with a nonzero speed_map offset
    EXPECT_TRUE(pwmEnableLevel(true, true, 128, false, true));
}
