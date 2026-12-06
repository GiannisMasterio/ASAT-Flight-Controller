// 1. Επικοινωνία & Ανάγνωση Αισθητήρων (Low-Level Drivers)
// 2. Βαθμονόμηση (Calibration) & Φιλτράρισμα Θορύβου
// 3. Τα Μαθηματικά της Στάσης (Sensor Fusion Algorithm)
// 4. Ακριβής Χρονομέτρηση ($dt$)
// Attitude and Heading Reference System
#pragma once

#include <math.h>
#include "hal.h" // Για το chThdSleepMilliseconds

const float gravity = 9.81f;
const float gravity_clemency = 1.5f;

class ASAT_AHRS {

   public:
      
     bool ahrs_calibrate_gyro();
     void ahrs_init();
     void ahrs_init_attitude();
     void update();
     
     float get_roll() const { return roll; }
     float get_pitch() const { return pitch; }
     float get_yaw() const { return yaw; }

   private:
    ASAT_AHRS() : roll(0.0f), pitch(0.0f), yaw(0.0f), last_update_us(0) {}
    
    float gyro_bias_x = 0.0f, gyro_bias_y = 0.0f, gyro_bias_z = 0.0f; // polwseis poy prokyptoyn apto arxiko calibration
    float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;

	uint32_t last_update_us = 0;

}