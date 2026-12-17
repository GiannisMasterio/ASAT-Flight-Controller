#include <AP_Math/AP_Math.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include "ASAT_RC_Channel.h"

#define SBUS_BYTE_SIZE 25
#define SBUS_CHANNELS 16
#define PWM_SIZE 16

class ASAT_SBusIn {

public:
    void init(void);
    void update(void);

private:
    bool decode(uint8_t* sbus_data_buffer);
    void convert_to_pwm(uint16_t* channels, uint32_t* pwm);
	void fill_rc_channels(uint32_t* pwm);

    uint8_t sbusDataBuffer[SBUS_BYTE_SIZE];
    uint16_t channels[SBUS_CHANNELS];
    uint8_t byteIndex = 0;

    uint16_t channels[SBUS_CHANNELS];
    uint32_t pwm[PWM_SIZE];

	bool frame_lost = false;
	bool faisafe = false;

	ASAT_RC_Channels& rc_channels; // Instance of ASAT_RC_Channels to hold the RC channel data
    AP_SerialManager serial_manager;
};


}