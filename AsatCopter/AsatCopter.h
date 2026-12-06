#include "Parameters.h"

#include <ASAT_AttitudeControl/ASAT_AttitudeControl.h>        // Attitude control library
#include <ASAT_AttitudeControl/ASAT_PosControl.h>                   // Position control library

#include <ASAT_RC_Channel.h>          

#include "ModeStabilize.cpp"

#include "ASAT_Scheduler.h"
#include <AP_HAL/AP_HAL.h>

#include <ASAT_Motors/ASAT_Motors.h>    
#include <ASAT_AHRS.h>
#include <ASAT_Scheduler.h>
#include <ASAT_SBusIn.h>
#include <AP_Baro.h>
#include <AP_GPS.h>
#include <AP_BattMonitor.h>
#include <AP_Notify.h> // led / buzzer
#include <AP_Filesystem.h> // for logging


class AsatCopter : public AP_HAL::HAL::Callbacks {

public:

    friend class Parameters;

    AsatCopter(void);

private:   
    
    void setup();
    void loop();

    Parameters params;
    
    ASAT_RC_Channels rc_handler;
    
    ASAT_RC_Channel& channel_roll = rc_handler.get_roll_channel();
    ASAT_RC_Channel& channel_yaw = rc_handler.get_yaw_channel();
    ASAT_RC_Channel& channel_pitch = rc_handler.get_pitch_channel();
    ASAT_RC_Channel& channel_throttle = rc_handler.get_throttle_channel();

    ASAT_AttitudeControl attitude_control;
    ASAT_PosControl pos_control;

	bool system_initialised = false;

    // ayta einai ownerships ayths ths klashs
    // de theloyme genika na kanoyme heap allocations gia na mh dhmioyrghsoyme fragmentation se periptwsh poy de kanoyme delete

    ASAT_Scheduler scheduler;
    ASAT_Motors    motors;
    ASAT_SBusIn    sbus;
    ASAT_AHRS      ahrs;
    AP_Baro barometer;
    AP_GPS gps;
    AP_BattMonitor battery;
    AP_Notify notifier; 

    };