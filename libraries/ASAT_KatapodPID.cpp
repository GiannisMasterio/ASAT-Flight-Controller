#include "ASAT_KatapodPID.h"

KatapodPID::KatapodPID() : total_error(0) {}

double KatapodPID::update(double target, double position, double vel, double dt) {
   
    double err = target - position;
    double control = Kp*err + Ki*total_error + Kd*vel;

    if ((control < output_max && control > output_min) || (control > output_max && err < 0) || (control < output_min && err > 0)) {
        total_error += err*dt;
    }

    return control;
}
