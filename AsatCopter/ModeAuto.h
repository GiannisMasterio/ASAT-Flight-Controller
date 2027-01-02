#pragma once
#include <stdint.h>
#include "Mode.h"

class ASAT_RC_Channel;

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int32_t int32;

// o AutoPilot θα βγαζει εξοδο στο AttitudeControl kai Altitude
// ayto ua to petyxainei me ControlTarget

// ayta einai ta epimerous state poy exw gia ton aytomato piloto

enum class AutoPilotState : u8 { // swzw xwro me to u8
    IDLE,  // anamonh
    TAKEOFF, // apogeiwsh
    NAVIGATION, // plohghsh pros to target
    STANDBY, // menei se mia thesh
    RTL, // epistrefei sto home
    AIRLAND, // PAEI STA X,Y TOU HOME KAI STAMATAEI XWRIS NA PAEI STO YPSOS POY HTAN ARXIKA
    LAND // prosgeiwsh
};

// analoga to mode tha stelnw diaforetika ta outputs

struct CopterState {
    float pos_north, pos_east, alt_meters;    // HomePosition - dld apo to systhma anaforas toy poy ksekinaw
    float vel_north, vel_east, vel_down;    // Ταχύτητα σε m/s - 3 συνιστωσες
    float yaw_rad;               
    bool  gps_healthy; 
    bool  rc_healthy;
    bool  armed;
};

struct Waypoint {
    float north_meters;
    float east_meters;
    float alt_meters;
};

// H CONTROL TARGET EINAI YPEYTHINH GIA UPDATE 

struct ControlTarget{
    float target_roll_rad;
    float target_pitch_rad;
    float target_yaw_rate_rads;
    float target_desired_throttle;
};

class ASAT_AutoPilot: public Mode{

public:
    void init();
    void loop();

    void set_home(double lat_deg, double lon_deg, float alt_m); // orizw home ekei poy ksekinaw
    bool add_waypoint(float north_m, float east_m, float alt_m); // bazw waypoint apo to GCS software
    void start_mission();
    
private:
    static constexpr int WAYPOINT_MAX_COUNT = 5;  // o compiler prepei apo prin na kserei gia na desmeysei
    Waypoint waypoints[WAYPOINT_MAX_COUNT];
    double home_lat_deg = 0.0;
    double home_lon_deg = 0.0;
    float  home_alt_m   = 0.0f;
    double cos_home_lat = 1.0; 
    bool   home_set     = false;
    
    ASAT_RC_Channels& rc_handler;

    AutoPilotState autopilot_state = AutoPilotState::IDLE; // ksekinaw me katastash anamonhs
    CopterState copter_state; 
    ControlTarget target_ctrl{0.0f, 0.0f, 0.0f, 0.0f};
    
    ControlTarget handle_takeoff(const CopterState& state, float dt);
    ControlTarget handle_navigation(const CopterState& state, float dt);
    ControlTarget handle_loiter(const CopterState& state, float dt);
    ControlTarget handle_rtl(const CopterState& state, float dt);
    ControlTarget handle_airland(const CopterState& state, float dt);
    ControlTarget handle_land(const CopterState& state, float dt);

    void compute_position_control(const CopterState& state, float target_north, float target_east, float dt, ControlTarget& out);
                                  
}

