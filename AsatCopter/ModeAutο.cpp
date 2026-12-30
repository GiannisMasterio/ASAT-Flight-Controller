#pragma once
#include "ModeAuto.h"

void ASAT_AutoPilot::init(){


 set_home(lat_deg, lon_deg, alt_m);
 attitude_control.set_angles_out(target_roll_rad, target_pitch_rad, target_yaw_rate_rads);
 attitude_control.set_throttle_out(pilot_desired_throttle);

};

void ASAT_AutoPilot::loop(){


  update(&state, dt);

};
    
void ASAT_AutoPilot::set_home(double lat_deg, double lon_deg, float alt_m){


}; 

bool ASAT_AutoPilot::add_waypoint(float north_m, float east_m, float alt_m){



}; // bazw waypoint apo to GCS software

void ASAT_AutoPilot::start_mission(){





}

void ASAT_AutoPilot::handle_loiter(){




};
    
void ASAT_AutoPilot::handle_takeoff(){




};
    

void ASAT_AutoPilot::handle_navigation(){




};
    

void ASAT_AutoPilot::handle_rtl(){




};

void ASAT_AutoPilot::handle_airland(){




};

void ASAT_AutoPilot::handle_land(){




};
    

ControlTarget ASAT_AutoPilot::update(const CopterState& state, float dt)
{
    ControlTarget target{};

    // We safe check first
    if (!state.armed) {
        autopilot_state = AutopilotState::IDLE;
        return target;
    }

    if (!state.gps_healthy && autopilot_state != AutopilotState::IDLE && autopilot_state  != AutopilotState::LAND) {
        autopilot_state  = AutopilotState::LAND; // Fallback αν χαθεί το GPS
    }

    switch (autopilot_state) {
        case AutopilotState::IDLE:
            return target;
        case AutopilotState::TAKEOFF:
            return handle_takeoff(state, dt);
        case AutopilotState::NAVIGATION:
            return handle_navigation(state, dt);
        case AutopilotState::LOITER:
            return handle_loiter(state, dt);
        case AutopilotState::RTL:
            return handle_rtl(state, dt);
        case AutopilotState::AIRLAND:
            return handle_airland(state, dt);
        case AutopilotState::LAND:
            return handle_land(state, dt);    
    }

    return target;
}

