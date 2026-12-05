#include "Parameters.h"
#include <ASAT_AttitudeControl/ASAT_AttitudeControl.h>        // Attitude control library
#include <ASAT_AttitudeControl/ASAT_PosControl.h>                   // Position control library
#include <RC_Channel_Copter.h>    
#include <ASAT_AHRS/ASAT_AHRS.h>       

// PARENT CLASS APO THN OPOIA OLA TA FLIGHT MODES TOU DRONE THE KANOYNE INHERIT

class Mode {

protected:

Parameters &params;

ASAT_PosControl *&pos_control;
ASAT_AHRS &ahrs;
ASAT_AttitudeControl *&attitude_control;

};