// Copyright (c) 2020 -	Bart Dring
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

/*
	This is a full featured TTL PWM spindle This does not include speed/power
	compensation. Use the Laser class for that.
*/

#include "OnOffSpindle.h"

#include <cstdint>

namespace Spindles {
    class PWM : public OnOff {
    public:
        PWM(const char* name) : OnOff(name) {}

        // PWM(Pin&& output, Pin&& enable, Pin&& direction, uint32_t minRpm, uint32_t maxRpm) :
        //     _min_rpm(minRpm), _max_rpm(maxRpm), _output_pin(std::move(output)), _enable_pin(std::move(enable)),
        //     _direction_pin(std::move(direction)) {}

        PWM(const PWM&)            = delete;
        PWM(PWM&&)                 = delete;
        PWM& operator=(const PWM&) = delete;
        PWM& operator=(PWM&&)      = delete;

        void init() override;
        void setSpeedfromISR(uint32_t dev_speed) override;
        IsrSpeedFn isr_speed_fn() override;
        void setState(SpindleState state, SpindleSpeed speed) override;
        bool isFixedPwm() const override { return _fixed_pwm_active; }
        void prechargePwm(SpindleSpeed speed) override;
        void config_message() override;
        // Configuration handlers:
        void validate() override { Spindle::validate(); }

        void group(Configuration::HandlerBase& handler) override {
            // The APB clock frequency is 80MHz and the maximum divisor
            // is 2^10.  The maximum precision is 2^20. 80MHz/2^(20+10)
            // is 0.075 Hz, or one cycle in 13.4 seconds.  We cannot
            // represent that in an integer so we set the minimum
            // frequency to 1 Hz.  Frequencies of 76 Hz or less use
            // the full 20 bit resolution, 77 to 152 Hz uses 19 bits,
            // 153 to 305 uses 18 bits, ...
            // At the other end, the minimum useful precision is 2^2
            // or 4 levels of control, so the max is 80MHz/2^2 = 20MHz.
            // Those might not be practical for many CNC applications,
            // but the hardware can handle them, so we let the
            // user choose.
            // @config pwm_hz
            // @default 5000
            // @tuning typical
            // PWM signal frequency. Resolution trades off against frequency -- 76Hz or
            // less gets the full 20-bit duty-cycle resolution, roughly halving for every
            // doubling of frequency above that, down to 4 levels (2 bits) at the 20MHz
            // ceiling. Not every value in that range is a practical CNC PWM frequency, but
            // the hardware supports the whole span, so it's left open.
            handler.item("pwm_hz", _pwm_freq, 1, 20000000);

            // @config fixed_pwm
            // @default false
            // @tuning typical
            // M2 Nano style control (requires enable_pin): keeps output_pin (IN) at the
            // fixed commanded PWM duty while enable_pin (L) rapidly fires and gates the output.
            handler.item("fixed_pwm", _fixed_pwm);

            // @default_for speed_map
            // @default 0=0% 10000=100%
            // @default_note applied by PWM::init() only when speed_map is left unset

            // @pin_attributes_for output_pin
            // @pin_attributes pwm
            OnOff::group(handler);
        }

        virtual ~PWM() {}

    protected:
        uint32_t _current_pwm_duty = 0;

        // Last level written to the enable pin by update_enable(): 0, 1, or -1 if unknown.
        volatile int8_t _enable_state = -1;

        // See PWMSpindle.cpp.  Honors disable_with_s0 against the output duty.
        void update_enable(bool run, uint32_t duty, bool from_isr, bool force);

        // Configurable
        uint32_t _pwm_freq        = 5000;
        bool     _fixed_pwm       = false;
        bool     _fixed_pwm_active = false;  // _fixed_pwm && _enable_pin.defined()

        void         set_output(uint32_t duty) override;
        void         deinit() override;
    };
}
