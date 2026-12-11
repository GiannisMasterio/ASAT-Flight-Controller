#include "ASAT_AttitudeControl.h"

ASAT_AttitudeControl::ASAT_AttitudeControl(ASAT_AHRS& ahrs, ASAT_Motors& motors)
        : _ahrs(ahrs), _motors(motors), roll_pid(), pitch_pid(), yaw_pid(), height_pid()
{
    active_controllers[0] = &roll_pid;
    active_controllers[1] = &pitch_pid;
    active_controllers[2] = &yaw_pid;
    active_controllers[3] = &height_pid;
}


void ASAT_AttitudeControl::reset_yaw_target_and_rate() {
    this->target_yaw_rate_rads = 0;
}

void ASAT_AttitudeControl::reset_active_controllers() {
    for (auto* controller : active_controllers) controller->reset();
}

void ASAT_AttitudeControl::set_angles_out(float target_roll_rad, float target_pitch_rad, float target_yaw_rate_rads, KatapodPID pid_controller[3], ASAT_AHRS ahrs, ASAT_Motors motors, double dt) {
    
    double target_angles[3] = {target_roll_rad, target_pitch_rad, target_yaw_rate_rads};
    
    current_angles[0] = ahrs.get_roll();
    current_angles[1] = ahrs.get_pitch();
    current_angles[2] = ahrs.get_yaw();

    for (int i = 0; i < 3; i++) {
        vel[i] = (current_angles[i] - prev_angles[i])/dt;
        prev_angles[i] = current_angles[i]; // we store the current angles to use them in the next iteration 
        control_angles[i] = active_controller[i]->update(target_angles[i], current_angles[i], vel[i], dt);
    }        
    
    motors.set_roll(control_angles[0]);
    motors.set_pitch(control_angles[1]);
    motors.set_yaw(control_angles[2]);
}

void ASAT_AttitudeControl::set_throttle_out(float pilot_desired_throttle, float target_height, float dt) {

    double current_roll = current_angles[0];
    double current_pitch = current_angles[1];
     
    double height = altitude_handler.get_current_height(); // height will not be include in AHRS

    double vel = (height - prev_height)/dt;
    double altitude_throttle_correction = active_controllers[3]->update(target_height, height, vel, dt);
    double throttle_compensated = (pilot_desired_throttle + altitude_throttle_correction) / (cos(current_roll) * cos(current_pitch));
    motors.set_throttle(throttle_compensated); // τελικό throttle command μετά τις διορθώσεις
    prev_height = height;
}