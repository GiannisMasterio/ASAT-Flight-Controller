#pragma once
#include "AsatCopter.h"
#include <AP_Param/AP_Param.h>

// Ένα απλό float ζει μόνο στη RAM: αν το αλλάξεις, μόλις βγάλεις την μπαταρία χάνεται,
//  και για να το ρυθμίσεις πρέπει κάθε φορά να κάνεις recompile και flash την Pixhawk.
// Με τα AP_* data types κερδίζεις 3 πράγματα:
// Μόνιμη αποθήκευση (Flash/FRAM): Έχουν ενσωματωμένες μεθόδους (.set_and_save(), .load()) που σώζουν την τιμή στη μνήμη της Pixhawk 6X ώστε να μένει ίδια μετά από reboot.


// ΠΙΝΑΚΑΣ VAR INFO: ο «κατάλογος» που συνδέει κάθε μεταβλητή με:

// το όνομά της (μέγιστο 16 χαρακτήρες, κεφαλαία),

// το key της από το enum, τη διεύθυνσή της στη μνήμη, την εργοστασιακή (default) τιμή της.

const AP_Param::Info AsatCopter::var_info[] = {
    GSCALAR(PID_ROLL_P,     "ASAT_ROLL_P",    0.15f),
    GSCALAR(PID_PITCH_P,    "ASAT_PITCH_P",   0.15f),
    GSCALAR(PID_YAW_P ,     "ASAT_YAW_P",    0.15f),
    GSCALAR(PID_ROLL_I,    "ASAT_ROLL_I",   0.15f),
    GSCALAR(PID_PITCH_I,     "ASAT_PITCH_I",    0.15f),
    GSCALAR(PID_YAW_I,    "ASAT_YAW_I",   0.15f),
    // Αυτό φέρνει αυτόματα ΟΛΕΣ τις BATT_MONITOR, BATT_CAPACITY, BATT_VOLT_MULT κ.λπ.!
    GOBJECT(battery,        "BATT_",          AP_BattMonitor),
    GOBJECT(ins,            "INS_",           AP_InertialSensor),
    GOBJECT(barometer,      "BARO_",          AP_Baro),

    // ΥΠΟΧΡΕΩΤΙΚΟ στο τέλος του πίνακα για να ξέρει η AP_Param πού σταματάει
    AP_VAREND
};

class Parameters {

   // χρησιμοποιω ενα μοναδικο id για καθε παραμετρο

private:

   enum {
        k_param_pid_roll_p     = 1,
        k_param_pid_pitch_p    = 2,
        k_param_pid_yaw_p     = 3,
        k_param_pid_roll_i     = 4,
        k_param_pid_pitch_i    = 5, 
        k_param_pid_yaw_i     = 6,
        k_param_battery        = 7
    };

public:
    AP_Float PID_ROLL_P;    
    AP_Float PID_PITCH_P;
    AP_Float PID_YAW_P;
    AP_Float PID_ROLL_I;
    AP_Float PID_PITCH_I;
    AP_Float PID_YAW_I;
};