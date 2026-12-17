#include "ASAT_KatapodPID.h"

KatapodPID::KatapodPID(double output_max, double output_min, double max_i_term, double min_i_term) : total_error(0) {
   this->output_max = output_max;
   this->output_min = output_min;
   this->max_i_term = max_i_term;
   this->min_i_term = min_i_term;
}

double KatapodPID::update(double target, double position, double vel, double dt) {

    double err = target - position;
    double control = Kp*err + Ki*total_error - Kd*vel;

    if ((control < output_max && control > output_min) || (control > output_max && err < 0) || (control < output_min && err > 0)) {
        total_error += err*dt;

        if (total_error > max_i_term/Ki) total_error = max_i_term/Ki;
        if (total_error < min_i_term/Ki) total_error = min_i_term/Ki;
        control = Kp*err + Ki*total_error - Kd*vel;
    }

    if (control > output_max) control = output_max;
    if (control < output_min) control = output_min;

    return control;
}
