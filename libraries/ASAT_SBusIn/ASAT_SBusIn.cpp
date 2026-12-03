#include <ASAT_SBusIn.h>
#include <AP_HAL/AP_HAL.h>

#define START_BYTE_HEX 0x0F
#define SBUS_FRAME_GAP_US 3000

void ASAT_SBusIn::sbus_decode(uint8_t *sbusDataBuffer) {
   
    uint8_t endByte = sbusDataBuffer[24];

    if (endByte != 0x00 && endByte != 0x04 && endByte != 0x14 && endByte != 0x24 && endByte != 0x34) {
        return false;
    }

    // Failsafe & Frame Lost flags 
    frame_lost = (sbusDataBuffer[23] & 0x04) != 0;
    failsafe = (sbusDataBuffer[23] & 0x08) != 0;

    for (uint8_t i = 0; i < PWM_SIZE; i++) {
        uint8_t pos = (i * 11) / 8;
        uint8_t shift = (i * 11) % 8;

        channels[i] = ((sbusDataBuffer[pos + 1] | (sbusDataBuffer[pos + 2] << 8) | (sbusDataBuffer[pos + 3] << 16)) >> shift) & 0x07FF;
    }

    return true;
}

// sigoura to sbus decode tha dexetai ena sbus paketo ws orisma opote

void ASAT_SBusIn::update()
{
    if (!initialised) {
        initialised = true;
        init();
    }

    if (sbus1_uart == nullptr) {
        return;
    }

    static uint32_t last_byte_us = 0;
    uint32_t now = AP_HAL::micros();

    while (sbus1_uart->available() > 0)
    {
        uint8_t incomingByte = sbus1_uart->read();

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

void ASAT_SBusIn::convert_to_pwm(uint16_t *channels, uint32_t *pwm) {
    for (uint8_t i = 0; i < PWM_SIZE; i++) {
        int32_t val = 1000 + (static_cast<int32_t>(channels[i]) - 172) * 1000 / (1811 - 172);
        pwm[i] = (static_cast<uint32_t>(constrain_int32(val, 800, 2200)));
    }
}

void ASAT_SBusIn::fill_rc_channels(uint32_t* pwm) {

        ASAT_RC_Channel roll_channel = rc_channels->get_roll_channel();
        ASAT_RC_Channel pitch_channel = rc_channels->get_pitch_channel();
        ASAT_RC_Channel yaw_channel = rc_channels->get_yaw_channel();
        ASAT_RC_Channel throttle_channel = rc_channels->get_throttle_channel();

		rc_channels->get_roll_channel().set_pwm(pwm[0]);
		rc_channels->get_pitch_channel().set_pwm(pwm[1]);
		rc_channels->get_yaw_channel().set_pwm(pwm[2]);
		rc_channels->get_throttle_channel().set_pwm(pwm[3]);
}