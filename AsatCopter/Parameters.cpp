#include "AsatCopter.h"

const AP_Param::Info AsatCopter::var_info[] = {

    // --- 1. Γενικά / Σύστημα ---
    GSCALAR(format_version,   "ASAT_FMT_VER",    0),
    GSCALAR(loop_rate_hz,     "ASAT_LOOP_HZ",    400),

    // --- 2. RC / ASAT_CRSF ---
    GSCALAR(crsf_baud,        "ASAT_CRSF_BAUD",  420000),
    GSCALAR(crsf_failsafe_ms, "ASAT_CRSF_FS_MS", 500),
    GSCALAR(rc_min_pwm,       "ASAT_RC_MIN",     1000),
    GSCALAR(rc_mid_pwm,       "ASAT_RC_MID",     1500),
    GSCALAR(rc_max_pwm,       "ASAT_RC_MAX",     2000),
    GSCALAR(rc_deadzone_us,   "ASAT_RC_DZ",      20),
    GSCALAR(rc_map_roll,      "ASAT_RC_MAP_R",   0),
    GSCALAR(rc_map_pitch,     "ASAT_RC_MAP_P",   1),
    GSCALAR(rc_map_throttle,  "ASAT_RC_MAP_T",   2),
    GSCALAR(rc_map_yaw,       "ASAT_RC_MAP_Y",   3),

    // --- 3. ASAT_AHRS_DCM ---
    GSCALAR(dcm_kp,           "ASAT_DCM_KP",     0.2f),
    GSCALAR(dcm_ki,           "ASAT_DCM_KI",     0.0087f),
    GSCALAR(dcm_kp_yaw,       "ASAT_DCM_KP_Y",   0.2f),
    GSCALAR(dcm_ki_yaw,       "ASAT_DCM_KI_Y",   0.01f),

    // --- 4. ASAT_AttitudeControl & ModeStabilize ---
    GSCALAR(angle_roll_p,     "ASAT_ANG_R_P",    4.5f),
    GSCALAR(angle_pitch_p,    "ASAT_ANG_P_P",    4.5f),
    GSCALAR(angle_yaw_p,      "ASAT_ANG_Y_P",    4.5f),

    GSCALAR(pid_roll_p,       "ASAT_ROLL_P",     0.15f),
    GSCALAR(pid_roll_i,       "ASAT_ROLL_I",     0.15f),
    GSCALAR(pid_roll_d,       "ASAT_ROLL_D",     0.0036f),
    GSCALAR(pid_roll_imax,    "ASAT_ROLL_IMAX",  0.5f),

    GSCALAR(pid_pitch_p,      "ASAT_PITCH_P",    0.15f),
    GSCALAR(pid_pitch_i,      "ASAT_PITCH_I",    0.15f),
    GSCALAR(pid_pitch_d,      "ASAT_PITCH_D",    0.0036f),
    GSCALAR(pid_pitch_imax,   "ASAT_PITCH_IMAX", 0.5f),

    GSCALAR(pid_yaw_p,        "ASAT_YAW_P",      0.15f),
    GSCALAR(pid_yaw_i,        "ASAT_YAW_I",      0.15f),
    GSCALAR(pid_yaw_d,        "ASAT_YAW_D",      0.0f),
    GSCALAR(pid_yaw_imax,     "ASAT_YAW_IMAX",   0.5f),

    GSCALAR(max_lean_deg,     "ASAT_MAX_LEAN",   30.0f),
    GSCALAR(max_yaw_rate_dps, "ASAT_MAX_YAW_R",  150.0f),

    // --- 5. ASAT_Altitude ---
    GSCALAR(thr_hover,        "ASAT_THR_HOVER",  0.5f),
    GSCALAR(alt_p,            "ASAT_ALT_P",      1.0f),
    GSCALAR(alt_vel_p,        "ASAT_ALT_V_P",    2.0f),
    GSCALAR(alt_vel_i,        "ASAT_ALT_V_I",    1.0f),
    GSCALAR(alt_vel_d,        "ASAT_ALT_V_D",    0.0f),
    GSCALAR(max_climb_ms,     "ASAT_CLIMB_MAX",  2.5f),
    GSCALAR(max_descent_ms,   "ASAT_DESC_MAX",   1.5f),

    // --- 6. ASAT_Motors ---
    GSCALAR(motor_pwm_min,    "ASAT_MOT_MIN",    1000),
    GSCALAR(motor_pwm_max,    "ASAT_MOT_MAX",    2000),
    GSCALAR(motor_pwm_idle,   "ASAT_MOT_IDLE",   1100),
    GSCALAR(arm_throttle_max, "ASAT_ARM_THR",    1050),

    // --- 7. ASAT_Autopilot / GPS όρια ---
    GSCALAR(gps_min_sats,     "ASAT_GPS_MINSAT", 6),
    GSCALAR(gps_max_hdop,     "ASAT_GPS_HDOP",   2.0f),
    GSCALAR(wp_speed_ms,      "ASAT_WP_SPD",     3.0f),
    GSCALAR(wp_radius_m,      "ASAT_WP_RAD",     2.0f),
    GSCALAR(rtl_alt_m,        "ASAT_RTL_ALT",    15.0f),

    // --- 8. Safety / Failsafe ---
    GSCALAR(fs_max_tilt_deg,  "ASAT_FS_TILT",    60.0f),
    GSCALAR(fs_batt_low_v,    "ASAT_FS_BATT_L",  14.0f),
    GSCALAR(fs_batt_crit_v,   "ASAT_FS_BATT_C",  13.2f),
    GSCALAR(fs_batt_ms,       "ASAT_FS_BATT_MS", 3000),

    // --- 9. Ενσωματωμένες βιβλιοθήκες AP_* (βγάλε σε σχόλιο όποιο δεν έχεις ακόμα στο AsatCopter.h) ---
    GOBJECT(battery,          "BATT",            AP_BattMonitor),
    GOBJECT(ins,              "INS",             AP_InertialSensor),
    GOBJECT(barometer,        "BARO",            AP_Baro),
    GOBJECT(gps,              "GPS",             AP_GPS),
    GOBJECT(notify,           "NTF_",            AP_Notify),
    GOBJECT(serial_manager,   "SERIAL",          AP_SerialManager),

    // ΥΠΟΧΡΕΩΤΙΚΟ στο τέλος του πίνακα
    AP_VAREND
};
