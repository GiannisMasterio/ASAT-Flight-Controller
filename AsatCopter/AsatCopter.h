#include "Parameters.h"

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

    };