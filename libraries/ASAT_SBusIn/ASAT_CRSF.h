#include <AP_Math/AP_Math.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include "ASAT_RC_Channel.h"

#define CRSF_BAUD_RATE 420000

// CRSF defines - πηρα help apton doughafield
#define CRSF_MAX_LENGTH 64    // CRSF Maximum packet Length
#define CRSF_NUM_CHANNELS 16  // Maximum number of channels in CRSF payload
#define CRSF_BYTE_SIZE 26
#define CRSF_CHANNELS 16
#define PWM_SIZE 16

#define CRSF_SYNC_BYTE 0xC8
#define CRSF_PAYLOAD_TYPE 0x16 // the payload contains 16 RC channels, packed into 11-bit values.

#define CRSF_TYPE_BATTERY 0x08 // in case we want to transmit or receive battery telemetry using CRSF

typedef uint8_t u8;
typedef uint32_t u32;
typedef int32_t int32;

class ASAT_CRSF {

public:
    void init(void);
    void update(void);

private:
    bool decode(u8* crsf_data_buffer);
    u8 calculate_crc(u8* buffer, u8 start, u8 end);
    void convert_to_pwm(u16* channels, u32* pwm);
    void fill_rc_channels(u32* pwm);

    u8 crsfDataBuffer[CRSF_BYTE_SIZE];
    u16 channels[CRSF_NUM_CHANNELS];
    u8 byteIndex = 0;

    u16 channels[CRSF_CHANNELS];
    u32 pwm[PWM_SIZE];

    ASAT_RC_Channels& rc_channels; // Instance of ASAT_RC_Channels to hold the RC channel data
};

}