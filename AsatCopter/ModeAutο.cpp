#include "ModeAuto.h"
#include <ASAT_RC_Channel.h>

namespace {
    constexpr double DegToRad        = 3.14159265358979323846 / 180.0;
    constexpr double MetersPerDegLat = 111319.5;
    constexpr float  Gravity         = 9.80665f;
}

// ta waypoinrs ekteloyntai kata to navigation
// ksekinaw me IDLE - > PAW TAKEOFF -> OTAN EIMAI READY PAW STO NAVIGATION
// shmantika notes:
// Από IDLE -> TAKEOFF: Δεν συμβαίνει ποτέ μόνο του. Το πυροδοτεί εξωτερική εντολή (από τον διακόπτη της τηλεκατεύθυνσης ή από το GCS).
// oi ypoloipes metabaseis ginontai mones toys mesa apo ton kwdika

void ASAT_AutoPilot::init(){

  autopilot_state = AutoPilotState::IDLE;
  waypoint_index  = 0;
  set_home(lat_deg, lon_deg, alt_m); // orizw to home sthn ekinnhsh
  // PREPEI NA GINEI GPS FIX GIA NA KANW SET HOME SWSTA

};

void ASAT_AutoPilot::loop(){


  update(&state, dt);

};

void ASAT_AutoPilot::add_waypoint(float north_meters, float east_meters, float alt_meters)
{
    if (waypoint_count >= WAYPOINT_MAX_COUNT) {
        return;
    }
    waypoints[waypoint_count++] = Waypoint{north_meters, east_meters, alt_meters};
} // bazw waypoint apo to GCS software

void ASAT_AutoPilot::clear_waypoints()
{
    waypoint_count = 0;
    waypoint_index = 0;
}
    
void ASAT_AutoPilot::set_home(double lat_deg, double lon_deg, float alt_m){

    this->home_lat_deg = lat_deg;
    this->home_lon_deg = lon_deg;
    this->home_alt_m   = alt_m;
    this->cos_home_lat = cos(lat_deg * DegToRad);
    this->home_set     = true;
}; 


void ASAT_AutoPilot::start_mission(){

    



}

void ASAT_AutoPilot::exit_mission(){
    
  autopilot_state = AutopilotState::RTL; // APLA EPISTREFW STO GROUND

}

// gia na kanei safe exit ton autopilot

void ASAT_AutoPilot::exit()
{
   
}

void ASAT_AutoPilot::trigger_takeoff(){


}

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
            return target; // DE KANW KATI APLA PERIMENW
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




ControlTarget  ASAT_AutoPilot::handle_loiter(){




};
    
ControlTarget ASAT_AutoPilot::handle_takeoff(){




};
    

ControlTarget ASAT_AutoPilot::handle_navigation(){
    
    ControlTarget target{};
    // an teleiwsane ta waypoints gyrna sto land
    
    if(waypoint_index >= waypoint_count){
        exit_mission();
        return target; // apla kanw return to target poy xw sto last call ths handle_navigation
    }
    
    if(current_waypoint_reached) { // move on to the next waypoint
        waypoint_index +=1;
        current_waypoint_reached = false;
    }
    
    // κανω process to current waypoint - ypologismos apostashs
    Waypoint current_waypoint = waypoints[waypoint_index];
    float dist_north = current_waypoint.north_meters - copter_state.pos_north;
    float dist_east = current_waypoint.east_meters  - copter_state.pos_east;
    float dist = sqrt(dist_north  * dist_north  + dist_east * dist_east);
  
    // to target ginetai fill 
    compute_position_control(current_waypoint.north_meters, current_waypoint.east_meters, dt, target);
    target.target_alt_meters = current_waypoint.alt_meters;

    if (dist > 2.0f) {
        _last_yaw_rad = atan2(de, dn);
    }
    target.yaw_rad = _last_yaw_rad;

    return target;
};
    

ControlTarget ASAT_AutoPilot::handle_rtl(){




};

ControlTarget ASAT_AutoPilot::handle_airland(){




};

ControlTarget ASAT_AutoPilot::handle_land(){




};
    

