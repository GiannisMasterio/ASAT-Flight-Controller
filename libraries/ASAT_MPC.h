#include "ASAT_AutoControl.h"

class MPC: public GenericController {
public:
    MPC();
    double update(double target, double position, double vel, double dt);
private:
    double total_error;

    void reset() { total_error = 0; }
};