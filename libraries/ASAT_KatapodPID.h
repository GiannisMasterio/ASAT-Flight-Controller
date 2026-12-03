#include "ASAT_AutoControl.h"

class KatapodPID: public GenericController {
public:
    KatapodPID();
    double update(double target, double position, double vel, double dt);
private:
    double total_error;

    double Kp, double Ki, double Kd;
	double int_limit = 1.0; // default integral limit

    void reset() { total_error = 0; }
};