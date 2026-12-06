#pragma once

#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_Math/AP_Math.h>

inline void imu_get_scaled_data(float* gx, float* gy, float* gz, float* ax, float* ay, float* az) {
    const AP_InertialSensor &ins = AP::ins();

    Vector3f gyro  = ins.get_gyro();  // Έτοιμο σε rad/s
    Vector3f accel = ins.get_accel(); // Έτοιμο σε m/s^2

    *gx = gyro.x;  *gy = gyro.y;  *gz = gyro.z;
    *ax = accel.x; *ay = accel.y; *az = accel.z;
}

// inline is necessary to be used to define a function across multiple files without linker errors