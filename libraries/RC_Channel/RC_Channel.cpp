#pragma once

#include <RC_Channel.h>

RC_Channel& get_roll_channel() {

	return this->roll_channel;
}

RC_Channel& get_pitch_channel() {

	return this->pitch_channel;
}

RC_Channel& get_yaw_channel() {

	return this->yaw_channel;
}

RC_Channel& get_throttle_channel() {

	return this->throttle_channel;
}

