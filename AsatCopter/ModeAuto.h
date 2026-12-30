#pragma once
#include <stdint.h>
#include "Mode.h"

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
    float pos_n, pos_e, alt_m;    // HomePosition - dld apo to systhma anaforas toy poy ksekinaw
    float vel_n, vel_e, vel_d;    // Ταχύτητα σε m/s - 3 συνιστωσες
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

class ASAT_AutoPilot(){

public:
    void init();
    void loop();

    void set_home(double lat_deg, double lon_deg, float alt_m); // orizw home ekei poy ksekinaw
    bool add_waypoint(float north_m, float east_m, float alt_m); // bazw waypoint apo to GCS software
    void start_mission();
    
private:

AutopilotState autopilot_state = AutopilotState::IDLE; // ksekinaw me katastash anamonhs
ControlTarget target_ctrl{0.0f, 0.0f, 0.0f, 0.0f};


}

