// Copyright (c) 2020 -	Bart Dring
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

/*
    This is a full featured TTL PWM spindle This does not include speed/power
    compensation. Use the Laser class for that.
*/
#include "PWMSpindle.h"
#include "System.h"  // sys
#include "GCode.h"   // gc_state.modal
#include "EnableLogic.h"

// ======================= PWM ==============================
/*
    This gets called at startup or whenever a spindle setting changes
    If the spindle is running it will stop and need to be restarted with M3Snnnn
*/

namespace Spindles {
    void PWM::init() {
        is_reversable = _direction_pin.defined();

        if (_output_pin.defined()) {
            if (_output_pin.capabilities().has(Pin::Capabilities::PWM)) {
                _output_pin.setAttr(Pin::Attr::PWM, _pwm_freq);
            } else {
                log_error(name() << " output pin " << _output_pin.name() << " cannot do PWM");
            }
        } else {
            log_error(name() << " output pin not defined");
        }

        _current_state    = SpindleState::Disable;
        _current_pwm_duty = 0;
        _enable_state     = -1;  // unknown, so the first update always writes the pin

        _fixed_pwm_active = _fixed_pwm && _enable_pin.defined();
        if (_fixed_pwm && !_enable_pin.defined()) {
            log_config_error(name() << " fixed_pwm requires enable_pin");
        }

        _enable_pin.setAttr(Pin::Attr::Output);
        _direction_pin.setAttr(Pin::Attr::Output);

        if (_speeds.size() == 0) {
            // The default speed map for a PWM spindle is linear from 0=0% to 10000=100%
            linearSpeeds(10000, 100.0f);
        }
        setupSpeeds(_output_pin.maxDuty());
        init_atc();
        config_message();
    }

    // Drives the enable pin from the run state and the duty being output.
    // With disable_with_s0 the pin follows "duty != 0", so a laser PSU "fire"
    // input is released for rapids, blank raster runs and S0 moves.
    // IRAM-safe: no logging, no allocation, one cached compare, and the pin is
    // only written when its level actually changes.
    void IRAM_ATTR PWM::update_enable(bool run, uint32_t duty, bool from_isr, bool force) {
        bool en = pwmEnableLevel(run, _disable_with_zero_speed, duty, sys.spindle_speed() == 0, !from_isr, _fixed_pwm_active);
        if (!force && int8_t(en) == _enable_state) {
            return;
        }
        _enable_state = int8_t(en);
        _enable_pin.synchronousWrite(en);
    }

    void IRAM_ATTR PWM::setSpeedfromISR(uint32_t dev_speed) {
        bool     run      = gc_state.modal.spindle != SpindleState::Disable;
        uint32_t out_duty = pwmOutputDuty(run, _fixed_pwm_active, dev_speed, _current_pwm_duty);
        // Order matters for the laser: power the PWM up before asserting enable,
        // and release enable before dropping the PWM, so the beam never appears
        // with a stale duty.  When enable does not change, the order is moot.
        if (dev_speed != 0) {
            set_output(out_duty);
            update_enable(run, dev_speed, true, false);
        } else {
            update_enable(run, dev_speed, true, false);
            set_output(out_duty);
        }
    }

    void PWM::prechargePwm(SpindleSpeed speed) {
        if (!_fixed_pwm_active || sys.abort() || speed == 0) {
            return;
        }
        SpindleState state = gc_state.modal.spindle;
        if (state == SpindleState::Disable) {
            return;
        }
        uint32_t dev_speed = mapSpeed(state, speed);
        if (dev_speed != 0) {
            set_output(dev_speed);
        }
    }

    // XXX this is the same as OnOff::setState so it might be possible to combine them
    void PWM::setState(SpindleState state, SpindleSpeed speed) {
        if (sys.abort()) {
            return;  // Block during abort.
        }

        if (!_output_pin.defined()) {
            log_config_error(name() << " spindle output_pin not defined");
        }

        bool     run       = state != SpindleState::Disable;
        uint32_t dev_speed = mapSpeed(state, speed);
        if (run) {  // Halt or set spindle direction and speed.
            // XXX this could wreak havoc if the direction is changed without first
            // spinning down.
            set_direction(state == SpindleState::Cw);
        }

        // rate adjusted spindles (laser) in M4 set power via the stepper engine, not here

        // set_output must go first on turn-on because of the way enable is used for level
        // converters on some boards; on disable/S0 release enable before lowering PWM.

        uint32_t enable_duty = dev_speed;
        uint32_t out_duty    = dev_speed;
        if (isRateAdjusted() && (state == SpindleState::Ccw)) {
            enable_duty = offSpeed();
            if (_fixed_pwm_active) {
                // M2 Nano behavior: pre-charge IN to commanded power while keeping L released.
                out_duty = pwmOutputDuty(true, true, dev_speed, _current_pwm_duty);
            } else {
                out_duty = offSpeed();
            }
        } else if (_fixed_pwm_active) {
            out_duty = pwmOutputDuty(run, true, dev_speed, _current_pwm_duty);
        }

        if (!run || enable_duty == 0) {
            // Not from the ISR, so the programmed S can be consulted too, and the pin is
            // always written (a previous M5/alarm path may have touched it).
            update_enable(run, enable_duty, false, true);
            set_output(out_duty);
        } else {
            set_output(out_duty);
            update_enable(run, enable_duty, false, true);
        }
        spindleDelay(state, speed);
    }

    // prints the startup message of the spindle config
    void PWM::config_message() {
        log_info(name() << " Spindle Ena:" << _enable_pin.name() << " Out:" << _output_pin.name() << " Dir:" << _direction_pin.name()
                        << " Freq:" << _pwm_freq << "Hz Period:" << _output_pin.maxDuty() << (_fixed_pwm_active ? " FixedPWM" : "")
                        << atc_info()

        );
    }

    void IRAM_ATTR PWM::set_output(uint32_t duty) {
        // to prevent excessive calls to pwmSetDuty, make sure duty has changed
        if (duty == _current_pwm_duty) {
            return;
        }

        _current_pwm_duty = duty;
        _output_pin.setDuty(duty);
    }

    void PWM::deinit() {
        stop();
        _enable_state = -1;
        _output_pin.setAttr(Pin::Attr::Input);
        _enable_pin.setAttr(Pin::Attr::Input);
        _direction_pin.setAttr(Pin::Attr::Input);
    }

    // Configuration registration
    namespace {
        SpindleFactory::InstanceBuilder<PWM> registration("PWM");
    }

    // Called from the step ISR in place of a virtual dispatch, which would have
    // to read this class's vtable out of flash.  IRAM_ATTR, and the qualified
    // call keeps it non-virtual.
    static void IRAM_ATTR pwm_speed_thunk(Spindle* s, uint32_t dev_speed) {
        static_cast<PWM*>(s)->PWM::setSpeedfromISR(dev_speed);
    }
    Spindle::IsrSpeedFn PWM::isr_speed_fn() {
        return pwm_speed_thunk;
    }
}
