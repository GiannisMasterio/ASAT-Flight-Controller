#include <ASAT_CRSF.h>
#include <AP_HAL/AP_HAL.h>

#define FC_SYNC_BYTE 0xC8 // not currently used

typedef uint8_t u8;
typedef uint32_t u32;
typedef int32_t int32;

// CRC most commonly stands for cyclic redundancy check
// error-detecting code that attaches a short check value to data blocks so networks and storage devices can spot accidental corruption.

void ASAT_CRSF::init(void) {
    crsf_uart = serial_manager.find_serial(AP_SerialManager::SerialProtocol_CRSF, 0);
    if (crsf_uart == nullptr) {
        return;
    }
    crsf_uart->begin(CRSF_BAUD_RATE);
    crsf_uart->configure_parity(0); // den exw parity bit sto CRSF
    crsf_uart->set_stop_bits(1); // 1 stop bit sto CRSF
    crsf_uart->set_options(crsf_uart->get_options() & ~AP_HAL::UARTDriver::OPTION_RXINV); // disable hardware inversion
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

    static u32 last_byte_us = 0;
    
    while (crsf_uart->available() > 0)
    {
        u8 incomingByte = crsf_uart->read(); // read from the uart port i assigned on init
        u32 now = AP_HAL::micros();

        if ((now - last_byte_us) > CRSF_FRAME_GAP_US) {
            byteIndex = 0;
        }
        last_byte_us = now;

        if (byteIndex == 0 && incomingByte != FC_SYNC_BYTE) {
            continue;
        }

        if (byteIndex == 1 && (incomingByte < 2 || incomingByte > 62)) {
            byteIndex = 0;
            continue;
        }

        crsfDataBuffer[byteIndex++] = incomingByte;

        if (byteIndex == CRSF_BYTE_SIZE)
        {
            byteIndex = 0;
            if (decode(crsfDataBuffer)) {
                convert_to_pwm(channels, pwm);
                fill_rc_channels(pwm);
            }
        }
    }
}

// error correction algorithmos
u8 ASAT_CRSF::calculate_crc(u8* buffer, u8 start, u8 end) {
    u8 crc = 0; // to crc tha nai ena residue - to arxikopoiw 0 apla

    // pernaw ola ta bytes tou paketou
    for (u8 i = start; i <= end; i++) {
        crc ^= buffer[i]; // mix to neo byte me oti exw hdh
        for (u8 bit = 0; bit < 8; bit++) {
            if ((crc & 0x80) != 0) { // an to pio aristera einai assos kane to parakatw
                crc = (crc << 1) ^ 0xD5; // επιλέχθηκε από το πρότυπο DVB-S2
            }
            else {
                crc = crc << 1;
            }
        }
    }
    return crc;
}

bool ASAT_CRSF::decode(u8* crsfDataBuffer) {

    // thelw 1 byte gia to address sync (crsfDataBuffer[0] == 0xC8) || (crsfDataBuffer[0] == 0xEA) | (crsfDataBuffer[0] == 0xEC))
    // + 1 byte gia na moy dwsei Μήκος των [Type + Payload + CRC8] --  2-62
    // + 1 byte frame code - type (0x16, 0x14, 0x08, 0x02)

    const u8 length = crsfDataBuffer[1];
    const u8 frame_type = crsfDataBuffer[2];
    
    if (length != 24 || frame_type != CRSF_PAYLOAD_TYPE) {
        return false;
    }

    u8 my_crc = calculate_crc(crsfDataBuffer, 2, length);   // bytes 2..24 (type + payload)
    u8 rx_crc = crsfDataBuffer[length + 1];                 // byte 25 (το CRC του δέκτη)

    if (my_crc != rx_crc) {
        return false;
    }

    // apto 3 kai meta ta kanw edw
    for (u8 i = 0; i < PWM_SIZE; i++) {
        u8 pos = (i * 11) / 8;
        u8 shift = (i * 11) % 8;
        channels[i] = ((crsfDataBuffer[pos + 3] | (crsfDataBuffer[pos + 4] << 8) | (crsfDataBuffer[pos + 5] << 16)) >> shift) & 0x07FF;
    }

    return true;
}

void ASAT_CRSF::convert_to_pwm(u16* channels, u32* pwm) {
    for (u8 i = 0; i < PWM_SIZE; i++) {
        int32 val = 1000 + (static_cast<int32>(channels[i]) - 172) * 1000 / (1811 - 172);
        pwm[i] = (static_cast<u32>(constrain_int32(val, 800, 2200)));
    }
}

void ASAT_CRSF::fill_rc_channels(u32* pwm) {

    ASAT_RC_Channel& roll_channel = rc_channels->get_roll_channel();
    ASAT_RC_Channel& pitch_channel = rc_channels->get_pitch_channel();
    ASAT_RC_Channel& yaw_channel = rc_channels->get_yaw_channel();
    ASAT_RC_Channel& throttle_channel = rc_channels->get_throttle_channel();

    roll_channel.set_pwm(pwm[0]);
    pitch_channel.set_pwm(pwm[1]);
    yaw_channel.set_pwm(pwm[2]);
    throttle_channel.set_pwm(pwm[3]);
}