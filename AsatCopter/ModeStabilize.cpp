#include "Mode.h"

enum class MotorState {
    SHUT_DOWN,          // Disarmed
    GROUND_IDLE,        // Armed alla 0 throttle
    THROTTLE_UNLIMITED  // Flight
};

class ModeStabilize {

private:
  MotorState motor_current_state = MotorState::SHUT_DOWN;
  ASAT_AttitudeControl& attitude_control;
  
public:
 ModeStabilize(ASAT_AttitudeControl& ac, ASAT_Motors& m)
        : attitude_control(ac), motors(m) {}
 void run() { 

  float target_roll_rad, target_pitch_rad;
  get_pilot_desired_lean_angles_rad(target_roll_rad, target_pitch_rad, attitude_control.lean_angle_max_rad(), attitude_control.lean_angle_max_rad());
  float pilot_desired_throttle = get_pilot_desired_throttle();  
  float target_yaw_rate_rads = get_pilot_desired_yaw_rate_rads();


  switch(motor_current_state) {

    case MotorState::SHUT_DOWN:
        // Disarmed: μηδένισε I-terms και κλείδωσε το yaw target στο τωρινό
        attitude_control.reset_yaw_target_and_rate();
        attitude_control.reset_active_controllers(); // tha kanei reset ton active controller poy exw px an exw PID tha mhdenizei to I term
        break;

    case MotorState::GROUND_IDLE:
        // Armed στο έδαφος: μηδένισε I-terms για να μην αναποδογυρίσει
        attitude_control.reset_yaw_target_and_rate();
        attitude_control.reset_active_controllers();
        break;

    case MotorState::THROTTLE_UNLIMITED:
         // Κανονική πτήση: δεν μηδενίζουμε τίποτα
        break;
    
  }
    
  attitude_control.set_angles_out(target_roll_rad, target_pitch_rad, target_yaw_rate_rads);
  attitude_control.set_throttle_out(pilot_desired_throttle);
}

};