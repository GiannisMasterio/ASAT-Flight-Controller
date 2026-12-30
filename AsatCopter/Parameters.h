#pragma once

#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>

// Για να αποθηκεύονται στη Flash/FRAM της Pixhawk 6X, όλες οι παράμετροι
// είναι AP_Int8 / AP_Int16 / AP_Int32 / AP_Float (όχι uint* ή bool).

class Parameters {
public:
    enum {
<<<<<<< Updated upstream
        k_format_version = 1,
    };

    // Μοναδικό ID για κάθε παράμετρο στη Flash/FRAM.
    // ΜΗΝ αλλάζεις νούμερα σε υπάρχουσες παραμέτρους — νέες πάντα στο τέλος.
    enum {
        k_param_format_version = 0,

        // Τα δικά σου υπάρχοντα IDs (1..7)
        k_param_pid_roll_p = 1,
        k_param_pid_pitch_p = 2,
        k_param_pid_yaw_p = 3,
        k_param_pid_roll_i = 4,
        k_param_pid_pitch_i = 5,
        k_param_pid_yaw_i = 6,
        k_param_battery = 7,

        // Ενσωματωμένες βιβλιοθήκες AP_* (μέσω GOBJECT)
        k_param_ins = 8,
        k_param_barometer = 9,
        k_param_gps = 10,
        k_param_notify = 11,
        k_param_serial_manager = 12,

        // Γενικά / Σύστημα
        k_param_loop_rate_hz = 13,

        // RC / ASAT_CRSF
        k_param_crsf_baud = 14,
        k_param_crsf_failsafe_ms = 15,
        k_param_rc_min_pwm = 16,
        k_param_rc_mid_pwm = 17,
        k_param_rc_max_pwm = 18,
        k_param_rc_deadzone_us = 19,
        k_param_rc_map_roll = 20,
        k_param_rc_map_pitch = 21,
        k_param_rc_map_throttle = 22,
        k_param_rc_map_yaw = 23,

        // ASAT_AHRS_DCM
        k_param_dcm_kp = 24,
        k_param_dcm_ki = 25,
        k_param_dcm_kp_yaw = 26,
        k_param_dcm_ki_yaw = 27,

        // ASAT_AttitudeControl & ModeStabilize
        k_param_angle_roll_p = 28,
        k_param_angle_pitch_p = 29,
        k_param_angle_yaw_p = 30,
        k_param_pid_roll_d = 31,
        k_param_pid_roll_imax = 32,
        k_param_pid_pitch_d = 33,
        k_param_pid_pitch_imax = 34,
        k_param_pid_yaw_d = 35,
        k_param_pid_yaw_imax = 36,
        k_param_max_lean_deg = 37,
        k_param_max_yaw_rate_dps = 38,

        // ASAT_Altitude
        k_param_thr_hover = 39,
        k_param_alt_p = 40,
        k_param_alt_vel_p = 41,
        k_param_alt_vel_i = 42,
        k_param_alt_vel_d = 43,
        k_param_max_climb_ms = 44,
        k_param_max_descent_ms = 45,

        // ASAT_Motors
        k_param_motor_pwm_min = 46,
        k_param_motor_pwm_max = 47,
        k_param_motor_pwm_idle = 48,
        k_param_arm_throttle_max = 49,

        // ASAT_Autopilot / GPS όρια
        k_param_gps_min_sats = 50,
        k_param_gps_max_hdop = 51,
        k_param_wp_speed_ms = 52,
        k_param_wp_radius_m = 53,
        k_param_rtl_alt_m = 54,

        // Safety / Failsafe
        k_param_fs_max_tilt_deg = 55,
        k_param_fs_batt_low_v = 56,
        k_param_fs_batt_crit_v = 57,
        k_param_fs_batt_ms = 58,
    };

    // --- Γενικά / Σύστημα ---
    AP_Int16 format_version;
    AP_Int16 loop_rate_hz;

    // --- RC / ASAT_CRSF ---
    AP_Int32 crsf_baud;
    AP_Int16 crsf_failsafe_ms;
    AP_Int16 rc_min_pwm;
    AP_Int16 rc_mid_pwm;
    AP_Int16 rc_max_pwm;
    AP_Int16 rc_deadzone_us;
    AP_Int8  rc_map_roll;      // 0 για AETR
    AP_Int8  rc_map_pitch;     // 1
    AP_Int8  rc_map_throttle;  // 2
    AP_Int8  rc_map_yaw;       // 3

    // --- ASAT_AHRS_DCM ---
    AP_Float dcm_kp;
    AP_Float dcm_ki;
    AP_Float dcm_kp_yaw;
    AP_Float dcm_ki_yaw;

    // --- ASAT_AttitudeControl & ModeStabilize ---
    AP_Float angle_roll_p;
    AP_Float angle_pitch_p;
    AP_Float angle_yaw_p;

    AP_Float pid_roll_p;
    AP_Float pid_roll_i;
    AP_Float pid_roll_d;
    AP_Float pid_roll_imax;

    AP_Float pid_pitch_p;
    AP_Float pid_pitch_i;
    AP_Float pid_pitch_d;
    AP_Float pid_pitch_imax;

    AP_Float pid_yaw_p;
    AP_Float pid_yaw_i;
    AP_Float pid_yaw_d;
    AP_Float pid_yaw_imax;

    AP_Float max_lean_deg;
    AP_Float max_yaw_rate_dps;

    // --- ASAT_Altitude ---
    AP_Float thr_hover;
    AP_Float alt_p;
    AP_Float alt_vel_p;
    AP_Float alt_vel_i;
    AP_Float alt_vel_d;
    AP_Float max_climb_ms;
    AP_Float max_descent_ms;

    // --- ASAT_Motors ---
    AP_Int16 motor_pwm_min;
    AP_Int16 motor_pwm_max;
    AP_Int16 motor_pwm_idle;
    AP_Int16 arm_throttle_max;

    // --- SAT_Autopilot / GPS όρια ---
    AP_Int8  gps_min_sats;
    AP_Float gps_max_hdop;
    AP_Float wp_speed_ms;
    AP_Float wp_radius_m;
    AP_Float rtl_alt_m;

    // --- Safety / Failsafe ---
    AP_Float fs_max_tilt_deg;
    AP_Float fs_batt_low_v;
    AP_Float fs_batt_crit_v;
    AP_Int16 fs_batt_ms;

    Parameters() {}
=======
        k_param_PID_ROLL_P  = 1,
        k_param_PID_PITCH_P = 2,
        k_param_PID_YAW_P   = 3,
        k_param_PID_ROLL_I  = 4,
        k_param_PID_PITCH_I = 5,
        k_param_PID_YAW_I   = 6,
        k_param_battery     = 7,
        k_param_ins         = 8,
        k_param_barometer   = 9
    };

    AP_Float PID_ROLL_P;
    AP_Float PID_PITCH_P;
    AP_Float PID_YAW_P;
    AP_Float PID_ROLL_I;
    AP_Float PID_PITCH_I;
    AP_Float PID_YAW_I;

    Parameters();
>>>>>>> Stashed changes
};
