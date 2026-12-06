#include "ASAT_AttitudeControl.h"
#include "ASAT_KatapodPID.h"
#include "ASAT_AHRS.h"
#include "ASAT_Motors.h"
#include <math.h>


ASAT_AttitudeControl::ASAT_AttitudeControl(): pid_controller()
{
    active_controller = &pid_controller;
}


void ASAT_AttitudeControl :: reset_yaw_target_and_rate(){
    this->target_yaw_rate_rads = 0;

}

void ASAT_AttitudeControl :: reset_active_controller() {
    active_controller->reset();
}

void ASAT_AttitudeControl::set_angles_out(float target_roll_rad, float target_pitch_rad, float target_yaw_rate_rads, KatapodPID pid_controller[3], ASAT_AHRS ahrs, ASAT_Motors motors, float dt) {
    
    float target_angles[3] = {target_roll_rad, target_pitch_rad, target_yaw_rate_rads};
    float prev_angles[3] = {ahrs.get_roll(), ahrs.get_pitch(), ahrs.get_yaw()};

    float position[3];
    float vel[3];
    float control[3];

    position[0] = ahrs.get_roll();
    position[1] = ahrs.get_pitch();
    position[2] = ahrs.get_yaw();

    for (int i = 0; i < 3; i++) {
        vel[i] = (position[i] - prev_position[i])/dt;
        control[i] = active_controller->update(target_angles[i], position[i], vel[i], dt);
        // control[i] = pid_controller[i].update(target[i], position[i], vel[i], dt);
    }        
    
    motors.set_roll(control[0]);
    motors.set_pitch(control[1]);
    motors.set_yaw(control[2]);
    for (int i = 0; i < 3; i++) {
     prev_position[i] = position[i];
    }                       
}

void ASAT_AttitudeControl::set_throttle_out(float pilot_desired_throttle, float target_height, KatapodPID pid_controller, ASAT_AHRS ahrs, ASAT_Motors motors, float dt) {
    float prev_height = ahrs.height;
    float height;
    float vel;
    float control;
    float throttle_compensated;
    height = ahrs.height;
    vel = (height - prev_height)/dt;
    control = pid_controller.update(target_height, height, vel, dt);
    throttle_compensated = pilot_desired_throttle / (cos(ahrs.roll) * cos(ahrs.pitch)) + control;
    motors.set_throttle(throttle_compensated);
    prev_height = height;
}