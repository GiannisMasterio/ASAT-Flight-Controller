void set_manual_throttle(double throttle) {
        manual_throttle_ = throttle;
}

void set_manual_angles(double roll_cmd, double pitch_cmd, double yaw_cmd) {
        manual_angles_[0] = roll_cmd;
        manual_angles_[1] = pitch_cmd;
        manual_angles_[2] = yaw_cmd;
}

void set_mode(FlightMode new_mode,
                                    double target_angles[3],
                                    double target_height,
                                    double dt) {
    if (new_mode == flight_mode_) {
        return;
    }

    double new_angles[3] = {
        ahrs.get_roll(),
        ahrs.get_pitch(),
        ahrs.get_yaw()
    };

    if (dt > 1e-9) {
        for (int i = 0; i < 3; i++) {
            vel[i] = (new_angles[i] - current_angles[i]) / dt;
        }
    }

    for (int i = 0; i < 3; i++) {
        prev_angles[i] = current_angles[i];
        current_angles[i] = new_angles[i];
    }

    double height = altitude_handler.get_current_height();
    double vel_h = (dt > 1e-9) ? (height - prev_height) / dt : 0.0;

    if (new_mode == FlightMode::Automatic) {
        for (int i = 0; i < 3; i++) {
            active_controller[i]->sync_to_output(
                last_angle_out_[i], target_angles[i], current_angles[i], vel[i]
            );
        }
        active_controllers[3]->sync_to_output(0.0, target_height, height, vel_h);
    } else {
        for (int i = 0; i < 3; i++) {
            manual_angles_[i] = last_angle_out_[i];
        }
        manual_throttle_ = last_throttle_out_;
    }

    flight_mode_ = new_mode;
}

void set_throttle_out(double pilot_desired_throttle, double target_height, double dt) {
        double current_roll = current_angles[0];
        double current_pitch = current_angles[1];

        double height = altitude_handler.get_current_height();
        double vel_h = (dt > 1e-9) ? (height - prev_height) / dt : 0.0;
        prev_height = height;

        double tilt_cos = cos(current_roll) * cos(current_pitch);
        double denom = (tilt_cos >= 0.5) ? tilt_cos : 0.5;

        double throttle_out = 0.0;

        if (flight_mode_ == FlightMode::Manual) {
            // Manual: δίνουμε εμείς το throttle
            throttle_out = manual_throttle_ / denom;
        } else {
            // Automatic: ο PID ύψους διορθώνει γύρω από το base throttle
            double correction = active_controllers[3]->update(target_height, height, vel_h, dt);
            throttle_out = (pilot_desired_throttle + correction) / denom;
        }

        motors.set_throttle(throttle_out);
        last_throttle_out_ = throttle_out;
    }

    void set_angles_out(double target_roll_rad, double target_pitch_rad,
                        double target_yaw_rate_rads, double dt) {
        double target_angles[3] = {target_roll_rad, target_pitch_rad, target_yaw_rate_rads};

        current_angles[0] = ahrs.get_roll();
        current_angles[1] = ahrs.get_pitch();
        current_angles[2] = ahrs.get_yaw();

        for (int i = 0; i < 3; i++) {
            vel[i] = (dt > 1e-9) ? (current_angles[i] - prev_angles[i]) / dt : 0.0;
            prev_angles[i] = current_angles[i];

            if (flight_mode_ == FlightMode::Automatic) {
                control_angles[i] = active_controller[i]->update(
                    target_angles[i], current_angles[i], vel[i], dt
                );
            } else {
                control_angles[i] = manual_angles_[i];
            }
        }

        motors.set_roll(control_angles[0]);
        motors.set_pitch(control_angles[1]);
        motors.set_yaw(control_angles[2]);
    }
