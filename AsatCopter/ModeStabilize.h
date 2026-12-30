#pragma once
#include "Mode.h"

enum class MotorState {
    SHUT_DOWN,
    GROUND_IDLE,
    THROTTLE_UNLIMITED
};

class ModeStabilize : public Mode {
public:
    using Mode::Mode; // ayto einai aparaithto gia na kanw inherit ton constructor
    void run();
    void set_motor_state(MotorState state) { motor_current_state = state; }

private:
    MotorState motor_current_state = MotorState::SHUT_DOWN;
};