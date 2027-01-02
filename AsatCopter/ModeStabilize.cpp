#include "ModeStabilize.h"

void ModeStabilize::run() {
    
    float target_roll_rad, target_pitch_rad;
    get_pilot_desired_lean_angles_rad(target_roll_rad, target_pitch_rad, attitude_control.lean_angle_max_rad());
    float pilot_desired_throttle = get_pilot_desired_throttle();
    float target_yaw_rate_rads = get_pilot_desired_yaw_rate_rads();

    switch (motor_current_state) {
        case MotorState::SHUT_DOWN:
            attitude_control.reset_yaw_target_and_rate();
            attitude_control.reset_active_controllers();
            pilot_desired_throttle = 0.0f;
            break;

        case MotorState::GROUND_IDLE:
            attitude_control.reset_yaw_target_and_rate();
            attitude_control.reset_active_controllers();
            pilot_desired_throttle = 0.0f;
            break;

        case MotorState::THROTTLE_UNLIMITED:
            break;
    }

    attitude_control.set_angles_out(target_roll_rad, target_pitch_rad, target_yaw_rate_rads);
    attitude_control.set_throttle_out(pilot_desired_throttle);
}
