class KatapodPID {
public:
    KatapodPID();
    double update(double Kp, double Ki, double Kd, double target, double position, double vel, double int_limit, double dt);
private:
    double total_error;
};