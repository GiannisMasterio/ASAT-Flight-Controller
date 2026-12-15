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
			output_min();
		}
}

void ASAT_Motors::mix_quad_x() {
    double available_range = max_out - min_out;

    double t = _throttle_in / 4.0;
    double r = _roll_in     / 4.0;
    double p = _pitch_in    / 4.0;
    double y = _yaw_in      / 4.0;

    double moment[4] = {
        +r + p + y, // FR
        -r + p - y, // FL
        +r - p - y, // BR
        -r - p + y  // BL
    };

    double mom_min = moment[0];
    double mom_max = moment[0];

    for (int i = 1; i < 4; i++) {
        if (moment[i] > mom_max) {
            mom_max = moment[i];
        }
        if (moment[i] < mom_min) {
            mom_min = moment[i];
        }
    }
    double spread  = mom_max - mom_min;

    // 1. Αν το άνοιγμα των ροπών ξεπερνά το διαθέσιμο εύρος των κινητήρων,
    //    κλιμακώνουμε συμμετρικά όλες τις ροπές (r, p, y) με k < 1.0
    double k = 1.0;
    if (spread > available_range && spread > 1e-9) {
        k = available_range / spread;
    }

    // Υπολογίζουμε τα άκρα των κινητήρων μετά την κλιμάκωση των ροπών
    double m_min = t + k * mom_min;
    double m_max = t + k * mom_max;

    // 2. Μετατοπίζουμε το κοινό throttle ώστε το [m_min, m_max] να μπει στο [min_out, max_out]
    double shift = 0.0;
    if (m_max > max_out) {
        shift = max_out - m_max;
    } else if (m_min < min_out) {
        shift = min_out - m_min;
    }

    // 3. Τελική έξοδος κινητήρων + αυστηρό clamp ασφαλείας
    for (int i = 0; i < 4; i++) {
        double val = t + shift + k * moment[i];
        if (val > max_out) val = max_out;
        if (val < min_out) val = min_out;
        _motor_out[i] = val;
    }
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

void ASAT_Motors::set_roll(double roll) { _roll_in = roll; }

void ASAT_Motors::set_pitch(double pitch) { _pitch_in = pitch; }

void ASAT_Motors::set_yaw(double yaw) { _yaw_in = yaw; }

void ASAT_Motors::set_throttle(double throttle) { _throttle_in = throttle; }

MotorState ASAT_Motors::get_motor_state(void) const {
	return _motor_state;
}
