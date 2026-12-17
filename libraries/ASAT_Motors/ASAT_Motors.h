#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

#include "ASAT_AttitudeControl.h"

extern const AP_HAL::HAL& hal;

#define PWM_MIN 1130
#define PWM_MAX 2000

// ASAT MOTORS IS RESPONSIBLE FOR THE MOTOR OUTPUTS AND THE MOTOR CONTROL ALGORITHMS

enum class MotorState {
	SHUT_DOWN,          // Disarmed
	GROUND_IDLE,        // Armed alla 0 throttle
	THROTTLE_UNLIMITED  // Flight
};

class ASAT_Motors {

public:
    ASAT_Motors(void) {};
	void init(void);
	void update(void);
	void set_armed(bool armed);
	MotorState get_motor_state(void) const;

    void set_roll(double roll);
    void set_pitch(double pitch);
    void set_yaw(double yaw);
    void set_throttle(double throttle);

private:
	double max_out;
	double min_out;
    void mix_quad_x();
    void write_pwm();

    bool _armed = false;
    MotorState _motor_state = MotorState::SHUT_DOWN;

    double _roll_in = 0.0f;
    double _pitch_in = 0.0f;
    double _yaw_in = 0.0f;
    double _throttle_in = 0.0f;

    double _motor_out[4] = { 0.0f, 0.0f, 0.0f, 0.0f };

	static constexpr float SPIN_ARM = 0.05f; // αυτο το ποσοστό είναι το ελάχιστο που χρειάζεται για να ξεκινήσει να γυρίζει η προπέλα
    static constexpr float SPIN_MIN = 0.10f; // αυτό είναι το ελάχιστο ποσοστό που θα στείλω στους κινητήρες όταν είμαι armed αλλά δεν έχω throttle
};
