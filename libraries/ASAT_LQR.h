#include "ASAT_AutoControl.h"

class LQR: public GenericController {
public:
    LQR();
    double update(double target, double position, double vel, double dt);
private:
    double total_error;

    void reset() { total_error = 0; }
};