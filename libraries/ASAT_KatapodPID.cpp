double pid(double Kp, double Ki, double Kd, double target, double position, double vel, double int_limit, double *total_error, double dt) {
    double err = target - position;
    if ((*total_error < int_limit && *total_error > -int_limit) || (*total_error > int_limit && err < 0) || (*total_error < -int_limit && err > 0)) {
        *total_error += err*dt;
    }
    double control = Kp*err + Ki*(*total_error) + Kd*vel;
    return control;
}
