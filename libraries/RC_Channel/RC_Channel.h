#pragma once

#include <AP_Math/AP_Math.h>

// H RC CHANNEL DIAXEIRIZETAI TA RADIO CHANNELS TOU TRANSMITTER
// metatrepei ta raw values se xrhsimes times 
class RC_Channel {

private: 
	uint16_t radio_input; // input value from the transmitter
	uint16_t radio_output; // output value for the autopilot
	uint16_t radio_minvalue; // minimum value for the channel
	uint16_t radio_maxvalue; // maximum value for the channel
	uint16_t radio_trim; // trim value for the channel (oudeterh timh)

public:
    RC_Channel(void);


};

// krataei olh th syllogh twn RC channels pou exei o transmitter

class RC_Channels {

 private:
	 RC_Channel& get_roll_channel() const;
	 RC_Channel& get_pitch_channel() const;
	 RC_Channel& get_yaw_channel() const;
	 RC_Channel& get_throttle_channel() const;
 public:
	RC_Channels(void);
};
