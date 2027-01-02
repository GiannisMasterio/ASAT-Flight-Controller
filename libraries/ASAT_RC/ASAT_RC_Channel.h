#pragma once

#include <AP_Math/AP_Math.h>


typedef uint8_t u8;
typedef uint32_t u32;
typedef int32_t int32;

// ME AYTO ELEGXW APTO TRANSMITTER SE POIO MODE THA EIMAI

enum class SwitchPos : uint8_t {
    LOW,   // π.χ. < 1300 us  (Manual / Stabilize)
    MID,   // π.χ. 1300-1700 us (π.χ. AltHold / Loiter)
    HIGH   // π.χ. > 1700 us  (Auto)
};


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

	SwitchPos get_switch_pos() const {
        if (radio_input < 1300) return SwitchPos::LOW;
        if (radio_input > 1700) return SwitchPos::HIGH;
        return SwitchPos::MID;
    }

};

// krataei olh th syllogh twn RC channels pou exei o transmitter

class ASAT_RC_Channels {

 private:
     ASAT_RC_Channel channels[MAX_CHANNELS];
     u32 last_update_ms = 0;
     bool     failsafe       = true;

	 ASAT_RC_Channel roll_channel;
	 ASAT_RC_Channel pitch_channel;
	 ASAT_RC_Channel yaw_channel;
	 ASAT_RC_Channel throttle_channel;
     ASAT_RC_Channel mode_channel; // CH5 / AUX1: διακόπτης Manual <-> Auto
	 ASAT_RC_Channel takeoff_channel;

	 void normalize_channels(); // normalizes the channels to a range of 0 to 1.0

 public:

	ASAT_RC_Channels(void);
	virtual void init();
    virtual void decode(u8* DataBuffer);
	void update();
    
	bool is_healthy() const;
	
	ASAT_RC_Channel& get_roll_channel();
	ASAT_RC_Channel& get_pitch_channel();
	ASAT_RC_Channel& get_yaw_channel();
	ASAT_RC_Channel& get_throttle_channel();
	ASAT_RC_Channel& get_mode_channel();
    ASAT_RC_Channel& get_takeoff_channel();
};
