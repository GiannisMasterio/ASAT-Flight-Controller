#pragma once

#include "Parameters.h"
#include <ASAT_AttitudeControl/ASAT_AttitudeControl.h>
#include <ASAT_AttitudeControl/ASAT_PosControl.h>
#include <ASAT_RC_Channel.h>
#include <ASAT_AHRS.h>
#include <ASAT_Motors/ASAT_Motors.h>

class Mode {
public:
    Mode(Parameters& p, ASAT_RC_Channels& rc, ASAT_AHRS& a,
         ASAT_Motors& m, ASAT_AttitudeControl& ac, ASAT_PosControl& pc)
        : params(p), rc_channels(rc), ahrs(a),
          motors(m), attitude_control(ac), pos_control(pc) {}

protected:
    void get_pilot_desired_lean_angles_rad(float& roll_out_rad, float& pitch_out_rad, float angle_max_rad) const;
    float get_pilot_desired_throttle() const;
    float get_pilot_desired_yaw_rate_rads() const;

    Parameters& params;
    ASAT_RC_Channels& rc_channels;
    ASAT_AHRS& ahrs;
    ASAT_Motors& motors;
    ASAT_AttitudeControl& attitude_control;
    ASAT_PosControl& pos_control;
};
