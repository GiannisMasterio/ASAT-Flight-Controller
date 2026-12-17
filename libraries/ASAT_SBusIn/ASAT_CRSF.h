#include <AP_Math/AP_Math.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include "ASAT_RC_Channel.h"

#define CRSF_BAUD_RATE 420000

// CRSF defines - πηρα help apton doughafield
#define CRSF_MAX_LENGTH 64    // CRSF Maximum packet Length
#define CRSF_NUM_CHANNELS 16  // Maximum number of channels in CRSF payload

#define CRSF_SYNC_BYTE 0xC8
#define CRSF_PAYLOAD_TYPE 0x16 // the payload contains 16 RC channels, packed into 11-bit values.

#define CRSF_TYPE_BATTERY 0x08 // in case we want to transmit or receive battery telemetry using CRSF

class ASAT_CRSF {

public:
    void update(void);
private:
    void crsf_init(void);
    bool crsf_decode(uint8_t* crsf_data_buffer);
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