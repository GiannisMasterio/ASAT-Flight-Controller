#include <AP_Math/AP_Math.h>
#include <AP_SerialManager/AP_SerialManager.h>

#define SBUS_BYTE_SIZE 25
#define SBUS_CHANNELS 16
#define PWM_SIZE 16

class ASAT_SBusIn {

public:
    ASAT_SBusIn(void);
    void sbus_decode(uint8_t* sbus_data_buffer);
	void update(void);

private:
    
    uint8_t sbusDataBuffer[SBUS_BYTE_SIZE];
    uint16_t channels[SBUS_CHANNELS];
    uint8_t byteIndex = 0;

    uint16_t channels[SBUS_CHANNELS];
    uint32_t pwm[PWM_SIZE];

	bool frame_lost = false;
	bool faisafe = false;

    AP_SerialManager serial_manager;
};


}