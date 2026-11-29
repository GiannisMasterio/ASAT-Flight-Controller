#include "Parameters.h"
#include <ASAT_AttitudeControl/ASAT_AttitudeControl.h>        // Attitude control library
#include <ASAT_AttitudeControl/ASAT_AttitudeControl_Multi.h>        // Attitude control library
#include <ASAT_AttitudeControl/ASAT_PosControl.h>                   // Position control library
#include <RC_Channel_Copter.h>                
#include "ModeStabilize.cpp"

class AsatCopter {

public:

    friend class Parameters;

    friend class AutoTune; // what this does?

    friend class ModeAltHold;
    friend class ModeAuto;
    friend class ModeAutoTune;
    friend class ModeCircle;
    friend class ModeGuided;
    friend class ModeLand;
    friend class ModeLoiter;
    friend class ModePosHold;
    friend class ModeStabilize;
    friend class _AutoTakeoff;
    
    AsatCopter(void);
    
private:    
    
    Parameters params;

    RC_Channel *channel_roll;
    RC_Channel *channel_yaw;
    RC_Channel *channel_pitch;

    ASAT_AttitudeControl *attitude_control;
    ASAT_PosControl *pos_control;
    };