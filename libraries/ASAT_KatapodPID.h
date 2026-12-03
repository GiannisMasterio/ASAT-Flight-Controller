class KatapodPID {
public:
    KatapodPID();
    double update(double target, double position, double vel, double int_limit, double dt);
private:
    double total_error;

    double Kp, double Ki, double Kd;
};