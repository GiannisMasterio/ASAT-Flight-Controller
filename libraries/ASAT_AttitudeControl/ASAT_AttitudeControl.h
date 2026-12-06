#pragma once
#include "AutoControl.h"

class ASAT_AttitudeControl {

    ASAT_AttitudeControl();
    
public:

    void reset_yaw_target_and_rate();
    void reset_active_controller();

    void set_angles_out(float target_roll_rad, float target_pitch_rad, float target_yaw_rate_rads);
    void set_throttle_out(float pilot_desired_throttle);

    GenericController* active_controller = nullptr; 
    KatapodPID pid_controller ;
    
};