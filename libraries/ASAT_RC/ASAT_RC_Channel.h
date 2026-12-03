#pragma once

#include <AP_Math/AP_Math.h>


// H RC CHANNEL DIAXEIRIZETAI TA RADIO CHANNELS TOU TRANSMITTER
// metatrepei ta raw values se xrhsimes times 
// einai se periptwsh poy exw MANUAL MODE

class ASAT_RC_Channel {

private: 
	uint16_t radio_input; // input value from the transmitter
	uint16_t radio_output; // output value for the autopilot
	uint16_t radio_minvalue; // minimum value for the channel
	uint16_t radio_maxvalue; // maximum value for the channel
	uint16_t radio_trim; // trim value for the channel (oudeterh timh)

	float normalized_value = 0.0f;

public:
    ASAT_RC_Channel(void);

	void set_radio_input(uint16_t value);
	void set_normalized_value(float value);

	uint16_t get_raw_value() const;
	uint16_t get_min_value() const;
	uint16_t get_max_value() const;

	float get_normalized_value() const;

};

// krataei olh th syllogh twn RC channels pou exei o transmitter

class ASAT_RC_Channels {

 private:

	 ASAT_RC_Channel roll_channel;
	 ASAT_RC_Channel pitch_channel;
	 ASAT_RC_Channel yaw_channel;
	 ASAT_RC_Channel throttle_channel;

	 ASAT_RC_Channel get_roll_channel() const;
	 ASAT_RC_Channel get_pitch_channel() const;
	 ASAT_RC_Channel get_yaw_channel() const;
	 ASAT_RC_Channel get_throttle_channel() const;

	 void normalize_channels(); // normalizes the channels to a range of 0 to 1.0
 public:
	ASAT_RC_Channels(void);
};
