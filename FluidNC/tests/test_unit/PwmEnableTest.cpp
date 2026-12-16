// Unit tests for the PWM/Laser spindle enable-pin (L) and fixed-PWM (IN) decisions.

#include <gtest/gtest.h>
#include "../../src/Spindles/EnableLogic.h"

using Spindles::pwmEnableLevel;
using Spindles::pwmOutputDuty;

TEST(PwmEnable, DefaultKeepsEnableWhileRunning) {
    // disable_with_s0 false, fixed_pwm false: enable follows only the run state, as before.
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
    EXPECT_FALSE(pwmEnableLevel(true, true, 0, false, true));   // M4 sets duty 0
    EXPECT_FALSE(pwmEnableLevel(true, true, 128, true, true));  // S0 with a nonzero speed_map offset
    EXPECT_TRUE(pwmEnableLevel(true, true, 128, false, true));
}

TEST(PwmEnable, FixedPwmGatesEnableEvenWithoutDisableWithS0) {
    // M2 Nano mode (fixed_pwm = true): L must always gate on duty != 0,
    // even if disable_with_s0 was left false in config.yaml.
    EXPECT_FALSE(pwmEnableLevel(true, false, 0, false, false, true));   // blank / rapid / stop -> L off
    EXPECT_TRUE(pwmEnableLevel(true, false, 600, true, false, true));   // burn segment -> L on
    EXPECT_FALSE(pwmEnableLevel(false, false, 600, false, false, true)); // M5 -> L off
    EXPECT_FALSE(pwmEnableLevel(true, false, 0, false, true, true));    // M4 stationary precharge -> L off
    EXPECT_TRUE(pwmEnableLevel(true, false, 600, false, true, true));   // M3 S>0 -> L on
    EXPECT_FALSE(pwmEnableLevel(true, false, 600, true, true, true));   // setState S0 -> L off
}

TEST(PwmOutputDuty, DefaultTracksRequestedDuty) {
    EXPECT_EQ(pwmOutputDuty(true, false, 800, 0), 800u);
    EXPECT_EQ(pwmOutputDuty(true, false, 0, 800), 0u);
    EXPECT_EQ(pwmOutputDuty(false, false, 0, 800), 0u);
}

TEST(PwmOutputDuty, FixedPwmHoldsInAcrossBlankRunsAndDropsOnDisable) {
    // Pre-charge / burn sets IN to 800
    EXPECT_EQ(pwmOutputDuty(true, true, 800, 0), 800u);
    // Blank raster run, overscan, rapid, or motion stop (requested_duty == 0 while running):
    // IN stays fixed at 800 while L cuts the beam.
    EXPECT_EQ(pwmOutputDuty(true, true, 0, 800), 800u);
    // New nonzero power level updates IN
    EXPECT_EQ(pwmOutputDuty(true, true, 500, 800), 500u);
    EXPECT_EQ(pwmOutputDuty(true, true, 0, 500), 500u);
    // M5 / stop / alarm (run == false): IN drops to 0
    EXPECT_EQ(pwmOutputDuty(false, true, 0, 500), 0u);
    // Before any nonzero power is commanded, IN remains 0
    EXPECT_EQ(pwmOutputDuty(true, true, 0, 0), 0u);
}
