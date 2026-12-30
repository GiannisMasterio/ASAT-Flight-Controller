#include "Mode.h"

void Mode::get_pilot_desired_lean_angles_rad(float& roll_out_rad, float& pitch_out_rad, float angle_max_rad) const
{
    // Μετατροπή από [0.0, 1.0] σε [-1.0, +1.0]
    float roll_norm = (rc_channels.get_roll_channel().get_normalized_value() - 0.5f) * 2.0f;
    float pitch_norm = (rc_channels.get_pitch_channel().get_normalized_value() - 0.5f) * 2.0f;

    roll_out_rad = roll_norm * angle_max_rad;
    pitch_out_rad = pitch_norm * angle_max_rad;
}

float Mode::get_pilot_desired_throttle() const
{
    return rc_channels.get_throttle_channel().get_normalized_value();
}

float Mode::get_pilot_desired_yaw_rate_rads() const
{
    float yaw_norm = (rc_channels.get_yaw_channel().get_normalized_value() - 0.5f) * 2.0f;
    return yaw_norm * attitude_control.yaw_rate_max_rads(); // ή όποια σταθερά/getter έχεις
}
