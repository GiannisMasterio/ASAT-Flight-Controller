#include "ASAT_Motors.h"

// PWM Hardware will be defined here
// this is executed before Scheduler init

void ASAT_Motors::init() {
	hal.rcout->init();
	for (uint8_t i = 0; i < 4; i++) {
		hal.rcout->enable_ch(i);
	}
	hal.rcout->set_freq(0x0F, 400);
	set_armed(false);

	output_min();
}

void ASAT_Motors::update() {
	if (!_armed || _motor_state == MotorState::SHUT_DOWN) {
		for (uint8_t i = 0; i < 4; i++) {
			_motor_out[i] = 0.0f;
		}
	}
	else if (_motor_state == MotorState::GROUND_IDLE) {
		for (uint8_t i = 0; i < 4; i++) {
			_motor_out[i] = SPIN_ARM; // παράμετρος που καθορίζει πόσο γρήγορα θα περιστρέφονται οι κινητήρες αμέσως μετά το ARM
		}
	}
	else {
		mix_quad_x();
	}

	write_pwm(); // σε καθε περιπτωση, γράφω τα pwm outputs στους κινητήρες - οποια κιαν ειναι αυτα
}

void ASAT_Motors::set_armed(bool armed) {
	    _armed = armed;
		if (!_armed) {
			_motor_state = MotorState::SHUT_DOWN;
			for (uint8_t i = 0; i < 4; i++) { // mhdenizw ta pwm outputs
				_motor_out[i] = 0.0f;
			}
		}
}

void ASAT_Motors::mix_quad_x() {

	_motor_out[0] = (_throttle_in + _roll_in + _pitch_in + _yaw_in)/4; //FR
	_motor_out[1] = (_throttle_in - _roll_in + _pitch_in - _yaw_in)/4; //FL
	_motor_out[2] = (_throttle_in + _roll_in - _pitch_in - _yaw_in)/4; //BR
	_motor_out[3] = (_throttle_in - _roll_in - _pitch_in + _yaw_in)/4; //BL
}

void ASAT_Motors::write_pwm() {

	for (uint8_t i = 0; i < 4; i++) {
		float pwm = map_float(_motor_out[i], 0.0f, 1.0f, PWM_MIN, PWM_MAX);
		hal.rcout->write(i, pwm); // grafw sta logical channels 0 -3 ta pwm outputs pou exw ypologisei
	}
}

void ASAT_Motors::output_min() { // i call this in setup of AsatCopter to properly initialize the esc

	for (uint8_t i = 0; i < 4; i++) {
		_motor_out[i] = 0.0f;
		float pwm = map_float(_motor_out[i], 0.0f, 1.0f, PWM_MIN, PWM_MAX);
		hal.rcout->write(i, pwm); 
	}
}

void ASAT_Motors::set_roll(float roll) { _roll_in = roll; }

void ASAT_Motors::set_pitch(float pitch) { _pitch_in = pitch; }

void ASAT_Motors::set_yaw(float yaw) { _yaw_in = yaw; }

void ASAT_Motors::set_throttle(float throttle) { _throttle_in = throttle; }

MotorState ASAT_Motors::get_motor_state(void) const {
	return _motor_state;
}