#include <ASAT_SBusIn.h>
#include <AP_HAL/AP_HAL.h>

#define START_BYTE_HEX 0x0F
#define SBUS_FRAME_GAP_US 3000

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int32_t int32;

void ASAT_SBusIn::init(u8* sbusDataBuffer) {

    sbus1_uart = serial_manager.find_serial(AP_SerialManager::SerialProtocol_RCIN, 0);
    if (sbus1_uart == nullptr) {
        return;
    }
    sbus1_uart->begin(SBUS_BAUD_RATE);
    sbus1_uart->configure_parity(2); // Even parity
    sbus1_uart->set_stop_bits(2);
    sbus1_uart->set_options(sbus1_uart->get_options() | AP_HAL::UARTDriver::OPTION_RXINV);
}

bool ASAT_SBusIn::decode(u8 *sbusDataBuffer) {
   
    u8 endByte = sbusDataBuffer[24];

    if (endByte != 0x00 && endByte != 0x04 && endByte != 0x14 && endByte != 0x24 && endByte != 0x34) {
        return false;
    }

    // Failsafe & Frame Lost flags 
    frame_lost = (sbusDataBuffer[23] & 0x04) != 0;
    failsafe = (sbusDataBuffer[23] & 0x08) != 0;

    for (u8 i = 0; i < PWM_SIZE; i++) {
        u8 pos = (i * 11) / 8;
        u8 shift = (i * 11) % 8;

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

    static u32 last_byte_us = 0;
    u32 now = AP_HAL::micros();

    while (sbus1_uart->available() > 0)
    {
        u8 incomingByte = sbus1_uart->read();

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
            decode(sbusDataBuffer); // decode sbus data from the buffer and store it in the channels array
            convert_to_pwm(channels, pwm);
			fill_rc_channels(pwm); // fill the rc_channels with the pwm values
        }

    }

}

void ASAT_SBusIn::convert_to_pwm(u16 *channels, u32 *pwm) {
    for (u8 i = 0; i < PWM_SIZE; i++) {
        int32 val = 1000 + (static_cast<int32>(channels[i]) - 172) * 1000 / (1811 - 172);
        pwm[i] = (static_cast<u32>(constrain_int32(val, 800, 2200)));
    }
}

void ASAT_SBusIn::fill_rc_channels(u32* pwm) {

        ASAT_RC_Channel& roll_channel = rc_channels->get_roll_channel();
        ASAT_RC_Channel& pitch_channel = rc_channels->get_pitch_channel();
        ASAT_RC_Channel& yaw_channel = rc_channels->get_yaw_channel();
        ASAT_RC_Channel& throttle_channel = rc_channels->get_throttle_channel();

		roll_channel.set_pwm(pwm[0]);
		pitch_channel.set_pwm(pwm[1]);
		yaw_channel.set_pwm(pwm[2]);
		throttle_channel.set_pwm(pwm[3]);
}