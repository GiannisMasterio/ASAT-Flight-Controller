#pragma once

class ASAT_Altitude {

public:
    ASAT_Altitude();
    void update(float target_height, float dt);
    void set_target_height(float target_height);
    float get_target_height() const;
    float get_current_height() const;
    float get_current_vertical_velocity() const;    


};    