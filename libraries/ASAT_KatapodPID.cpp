#include "ASAT_KatapodPID.h"

#include "ASAT_KatapodPID.h"

KatapodPID::KatapodPID() : total_error(0) {}

double KatapodPID::update(double Kp, double Ki, double Kd, double target, double position, double vel,
    double int_limit, double dt) {
    double err = target - position;
    if ((total_error < int_limit && total_error > -int_limit) || (total_error > int_limit && err < 0) || (total_error < -int_limit && err > 0)) {
        total_error += err*dt;
    }
    double control = Kp*err + Ki*total_error + Kd*vel;
    return control;
}
