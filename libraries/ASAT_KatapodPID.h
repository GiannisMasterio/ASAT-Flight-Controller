#include "ASAT_AutoControl.h"

class KatapodPID: public GenericController {

public:
    KatapodPID(double output_max, double output_min, double max_i_term, double min_i_term);
    double update(double target, double position, double vel, double dt) override;

private:
    double total_error;

    double Kp = 0.15; // default proportional gain
    double Ki = 0; // default integral gain
    double Kd = 0; // default derivative gain

	double output_max;
	double output_min;
	double max_i_term;
	double min_i_term;

    void reset() override { total_error = 0; }
};
