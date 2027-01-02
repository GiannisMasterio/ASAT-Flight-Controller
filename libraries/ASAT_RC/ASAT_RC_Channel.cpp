#pragma once

#include <ASAT_RC_Channel.h>

ASAT_RC_Channel::ASAT_RC_Channel(void) {};
ASAT_RC_Channels::ASAT_RC_Channels(void) {};


// prepei na moy gyrisei references gia na mporw na kanw set kai get sta channels

ASAT_RC_Channel& ASAT_RC_Channels::get_roll_channel() {
	return this->roll_channel;
}

ASAT_RC_Channel& ASAT_RC_Channels::get_pitch_channel() {
	return this->pitch_channel;
}

ASAT_RC_Channel& ASAT_RC_Channels::get_yaw_channel() {
	return this->yaw_channel;
}

ASAT_RC_Channel& ASAT_RC_Channels::get_throttle_channel() {
	return this->throttle_channel;
}

ASAT_RC_Channel& get_mode_channel(){
    return this->mode_channel;
}

ASAT_RC_Channel& get_takeoff_channel(){
    return this->takeoff_channel;
}

void ASAT_RC_Channels::normalize_channels() {
	// Normalize the channels to a range of 0 to 1.0
	roll_channel.set_normalized_value((static_cast<float>(roll_channel.get_raw_value()) - roll_channel.get_min_value()) / (roll_channel.get_max_value() - roll_channel.get_min_value()));
	pitch_channel.set_normalized_value((static_cast<float>(pitch_channel.get_raw_value()) - pitch_channel.get_min_value()) / (pitch_channel.get_max_value() - pitch_channel.get_min_value()));
	yaw_channel.set_normalized_value((static_cast<float>(yaw_channel.get_raw_value()) - yaw_channel.get_min_value()) / (yaw_channel.get_max_value() - yaw_channel.get_min_value()));
	throttle_channel.set_normalized_value((static_cast<float>(throttle_channel.get_raw_value()) - throttle_channel.get_min_value()) / (throttle_channel.get_max_value() - throttle_channel.get_min_value()));
}