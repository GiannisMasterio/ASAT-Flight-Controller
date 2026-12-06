#pragma once
#include "ASAT_AutoControl.h"
#include "ASAT_KatapodPID.h"
#include "ASAT_AHRS.h"
#include "ASAT_Motors.h"
#include "ASAT_Altitude.h"
#include <math.h>

class ASAT_AttitudeControl {

    ASAT_AttitudeControl();
    
public:

    void reset_yaw_target_and_rate();
    void reset_active_controllers();

    void set_angles_out(float target_roll_rad, float target_pitch_rad, float target_yaw_rate_rads);
    void set_throttle_out(float pilot_desired_throttle);

    GenericController* active_controllers[4] = {nullptr};
    KatapodPID roll_pid;
    KatapodPID pitch_pid; 
    KatapodPID yaw_pid;
    KatapodPID height_pid;
private:
    ASAT_AHRS& ahrs;
    ASAT_Motors& motors;
    ASAT_Altitude& altitude_handler;

    float prev_angles[3] = {ahrs.get_roll(), ahrs.get_pitch(), ahrs.get_yaw()};
    float vel[3] = {0.0, 0.0, 0.0};
    float control_angles[3] = {0.0, 0.0, 0.0}; // Roll, Pitch, Yaw respectively
    float current_angles[3] = {0.0, 0.0, 0.0};
    float prev_height = 0.0f;
};