#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>


namespace ASAT {

class LP1Filter { // 1ης τάξης low-pass φίλτρο
  public:
    void init(float cutoff_hz, float sample_rate_hz);
    float apply(float input);
    void reset(float initial_value = 0.0f);

   private:
     float _alpha = 1.0f;
     float _state = 0.0f;
     bool  _enabled = false;
};

class LP2Filter { // 2ης τάξης low-pass (δύο LP1 στη σειρά)
public:
    void init(float cutoff_hz, float sample_rate_hz);
    float apply(float input);
    void reset(float initial_value = 0.0f);

private:
    LP1Filter _stage1;
    LP2Filter _stage2;
};

// Biquad (Direct Form II Transposed): Butterworth LPF και Notch
class BiquadFilter {
public:
    void init_butterworth_lpf(float cutoff_hz, float sample_rate_hz);
    void init_notch(float center_hz, float sample_rate_hz, float q);
    float apply(float input);
    void reset();

private:
    float _b0 = 1.0f, _b1 = 0.0f, _b2 = 0.0f;
    float _a1 = 0.0f, _a2 = 0.0f;
    float _d1 = 0.0f, _d2 = 0.0f;
    bool  _enabled = false;
};

}
