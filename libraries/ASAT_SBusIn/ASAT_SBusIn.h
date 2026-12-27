#include <AP_Math/AP_Math.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include "ASAT_RC_Channel.h"

#define SBUS_BYTE_SIZE 25
#define SBUS_CHANNELS 16
#define PWM_SIZE 16

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int32_t int32;

class ASAT_SBusIn {

public:
    void init(u8* sbusDataBuffer);
    void update(void);

private:
    bool decode(u8* sbus_data_buffer);
    void convert_to_pwm(u16* channels, u32* pwm);
	void fill_rc_channels(u32* pwm);

    u8 sbusDataBuffer[SBUS_BYTE_SIZE];
    u16 channels[SBUS_CHANNELS];
    u8 byteIndex = 0;

    u16 channels[SBUS_CHANNELS];
    u32 pwm[PWM_SIZE];

	bool frame_lost = false;
	bool faisafe = false;

	ASAT_RC_Channels& rc_channels; // Instance of ASAT_RC_Channels to hold the RC channel data
    AP_SerialManager serial_manager;
};


}