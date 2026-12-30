#pragma once

#include "ASAT_Filter.h"

#define pi 3.14159265358979323846f
#define Pt2CutoffScale 1.553773974f
#define kButterworthQ 0.70710678f

bool BiquadFilter::nyquist_check_pass(float cutoff_hz, float sample_rate_hz) {

    if (sample_rate_hz <= 0.0f || cutoff_hz <= 0.0f || cutoff_hz >= 0.5f * sample_rate_hz) {
        return false;
    }
    return true;
}

void BiquadFilter::init_butterworth_lpf(float cutoff_hz, float sample_rate_hz)
{
    if (!nyquist_check_pass(cutoff_hz, sample_rate_hz)) return;

    const float omega = 2.0f * pi * (cutoff_hz / sample_rate_hz); // κανονικοποιημένη γωνιακή συχνότητα
    const float sn = sinf(omega);
    const float cs = cosf(omega);

    const float alpha = sn / (2.0f * kButterworthQ); // καθορίζει το πλάτος/απόσβεση
    const float inv_a0 = 1.0f / (1.0f + alpha);

    _b0 = ((1.0f - cs) * 0.5f) * inv_a0;
    _b1 = (1.0f - cs) * inv_a0;
    _b2 = _b0;

    _a1 = (-2.0f * cs) * inv_a0;
    _a2 = (1.0f - alpha) * inv_a0;

    _enabled = true;
}

float BiquadFilter::apply(float input)
{
    if (!_enabled) {
        return input;
    }

    const float out = _b0 * input + _d1;
    _d1 = _b1 * input - _a1 * out + _d2; // for (n+1) cycle
    _d2 = _b2 * input - _a2 * out; // for (n+2) cycle
    
    return out;
}

void BiquadFilter::reset()
{
    _d1 = 0.0f;
    _d2 = 0.0f;
}