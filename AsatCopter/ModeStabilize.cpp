enum class MotorState {
    SHUT_DOWN,          // Disarmed
    GROUND_IDLE,        // Armed alla 0 throttle
    THROTTLE_UNLIMITED  // Flight
};

class ModeStabilize {
 
 public:
 
   void run() {
   
    case MotorState::SHUT_DOWN:
        // Disarmed: μηδένισε I-terms και κλείδωσε το yaw target στο τωρινό
        attitude_control.reset_yaw_target_and_rate();
        attitude_control.reset_active_controller(); // tha kanei reset ton active controller poy exw px an exw PID tha mhdenizei to I term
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


};