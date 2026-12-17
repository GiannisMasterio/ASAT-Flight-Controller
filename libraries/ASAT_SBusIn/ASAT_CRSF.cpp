#include <ASAT_CRSF.h>
#include <AP_HAL/AP_HAL.h>

#define START_BYTE_HEX 0xC8
#define SBUS_FRAME_GAP_US 3000

void ASAT_CRSF::crsf_init(void) {



}

bool ASAT_CRSF::crsf_decode(uint8_t* crsfDataBuffer) {

    uint8_t endByte = crsfDataBuffer[24];


    for (uint8_t i = 0; i < PWM_SIZE; i++) {
        uint8_t pos = (i * 11) / 8;
        uint8_t shift = (i * 11) % 8;

        channels[i] = ((crsfDataBuffer[pos + 3] | (crsfDataBuffer[pos + 4] << 8) | (crsfDataBuffer[pos + 5] << 16)) >> shift) & 0x07FF;
    }

    return true;
}

// sigoura to sbus decode tha dexetai ena sbus paketo ws orisma opote

void ASAT_CRSF::update()
{
    if (!initialised) {
        initialised = true;
        init();
    }

    if (crsf_uart == nullptr) {
        return;
    }

    static uint32_t last_byte_us = 0;
    uint32_t now = AP_HAL::micros();

    while (crsf_uart->available() > 0)
    {
        uint8_t incomingByte = crsf_uart->read();

        if ((now - last_byte_us) > SBUS_FRAME_GAP_US) {
            byteIndex = 0;
        }
        last_byte_us = now;

        if (byteIndex == 0 && incomingByte != START_BYTE_HEX) {
            continue;
        }

        sbusDataBuffer[byteIndex++] = incomingByte;

        if (byteIndex == SBUS_BYTE_SIZE)
        {
            byteIndex = 0;
            sbus_decode(sbusDataBuffer); // decode sbus data from the buffer and store it in the channels array
            convert_to_pwm(channels, pwm);
            fill_rc_channels(pwm); // fill the rc_channels with the pwm values
        }

    }

}

void ASAT_CRSF::convert_to_pwm(uint16_t* channels, uint32_t* pwm) {
    for (uint8_t i = 0; i < PWM_SIZE; i++) {
        int32_t val = 1000 + (static_cast<int32_t>(channels[i]) - 172) * 1000 / (1811 - 172);
        pwm[i] = (static_cast<uint32_t>(constrain_int32(val, 800, 2200)));
    }
}

void ASAT_CRSF::fill_rc_channels(uint32_t* pwm) {

    ASAT_RC_Channel& roll_channel = rc_channels->get_roll_channel();
    ASAT_RC_Channel& pitch_channel = rc_channels->get_pitch_channel();
    ASAT_RC_Channel& yaw_channel = rc_channels->get_yaw_channel();
    ASAT_RC_Channel& throttle_channel = rc_channels->get_throttle_channel();

    roll_channel.set_pwm(pwm[0]);
    pitch_channel.set_pwm(pwm[1]);
    yaw_channel.set_pwm(pwm[2]);
    throttle_channel.set_pwm(pwm[3]);
}