#include "ASAT_AutoControl.h"

class KatapodPID: public AutoControl {
public:
    KatapodPID();
    double update(double target, double position, double vel, double int_limit, double dt);
private:
    double total_error;

    double Kp, double Ki, double Kd;
};