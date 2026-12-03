#include "Parameters.h"

#include <ASAT_AttitudeControl/ASAT_AttitudeControl.h>        // Attitude control library
#include <ASAT_AttitudeControl/ASAT_PosControl.h>                   // Position control library

#include <RC_Channel_Copter.h>          

#include "ModeStabilize.cpp"

#include <AP_HAL/AP_HAL.h>

#include <ASAT_Motors/ASAT_Motors.h>    
#include <ASAT_AHRS.h>
#include <ASAT_Scheduler.h>
#include <ASAT_SBusIn.h>

class AsatCopter : public AP_HAL::HAL::Callbacks {

public:

    friend class Parameters;
    friend class AutoTune; // what this does?
    friend class ModeAltHold;

    
    AsatCopter(void);

private:   
    
    Parameters params;

    RC_Channel *channel_roll;
    RC_Channel *channel_yaw;
    RC_Channel *channel_pitch;
    RC_Channel* channel_throttle;

    ASAT_AttitudeControl *attitude_control;
    ASAT_PosControl *pos_control;

	bool initialised = false;

    void setup();
	void init(void);
    void loop();
    ASAT_Scheduler scheduler;
    ASAT_Motors    motors;
    ASAT_SBusIn    sbus;
    ASAT_AHRS      ahrs;

    };