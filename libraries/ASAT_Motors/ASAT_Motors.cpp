#include "ASAT_Motors.h"

// PWM Hardware will be defined here
// this is executed before Scheduler init

void ASAT_Motors::init() {
	hal.rcout->init();
	for (uint8_t i = 0; i < 4; i++) {
		hal.rcout->enable(i);
	}
	hal.rcout->set_freq(0x0F, 400);
	set_armed(false);
}

void ASAT_Motors::update() {
	if (!_armed || _spool_state == SpoolState::SHUT_DOWN) {
		for (uint8_t i = 0; i < 4; i++) {
			_motor_out[i] = 0.0f;
		}
	}
	else if (_spool_state == SpoolState::GROUND_IDLE) {
		for (uint8_t i = 0; i < 4; i++) {
			_motor_out[i] = SPIN_ARM;
		}
	}
	else {
		mix_quad_x();
	}

	write_pwm();
}

void ASAT_Motors::set_armed(bool armed) {
	    _armed = armed;
		if (!_armed) {
			_spool_state = SpoolState::SHUT_DOWN;
			for (uint8_t i = 0; i < 4; i++) { // mhdenizw ta pwm outputs
				_motor_out[i] = 0.0f;
			}
		}
}

void ASAT_Motors::mix_quad_x() {

	// edw tha prostethei o kwdikas gia to mixing twn pwm outputs gia quad x configuration
}

void ASAT_Motors::write_pwm() {

	for (uint8_t i = 0; i < 4; i++) {
		float pwm = map_float(_motor_out[i], 0.0f, 1.0f, PWM_MIN, PWM_MAX);
		hal.rcout->write(i, pwm);
	}
}

void ASAT_Motors::set_roll(float roll) { _roll_in = roll; }

void ASAT_Motors::set_pitch(float pitch) { _pitch_in = pitch; }

void ASAT_Motors::set_yaw(float yaw) { _yaw_in = yaw; }

void ASAT_Motors::set_throttle(float throttle) { _throttle_in = throttle; }

MotorState ASAT_Motors::get_motor_state(void) const {
	return _spool_state;
}