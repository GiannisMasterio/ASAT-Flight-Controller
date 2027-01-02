#include "AsatCopter.h"

const AP_HAL::HAL& hal = AP_HAL::get_HAL(); // GLOBAL Hal Instance to talk with hardware 
AsatCopter asatcopter;

// orizw ta tasks poy tha trexoyne sto fast loop tou scheduler 
// ayta einai ta tasks ta opoia de tha ginontai synexeia

static Task scheduler_tasks[] = {
     // to syntax moy : {lamba_function, us period, max_exec_time, log_performance_bit}
	 // 400 HZ // FAST LOOP: AHRS -> ATTITUDE -> MOTORS
     { []() { asatcopter.fast_loop(); }, 2500, 1500, 0 },
	 // 50 HZ RECEIVER - LED/BUZZER
	 { []() { asatcopter.read_rc(); },         20000,  300,  0 },
     { []() { asatcopter.update_notify(); },   20000,  200,  0 },
	 // 10 HZ -- BATTERY - BAROMETER
    { []() { asatcopter.update_battery(); },  100000, 300,  0 },
    { []() { asatcopter.update_baro(); },     100000, 400,  0 }
};

AsatCopter::AsatCopter(void)
    : scheduler(scheduler_tasks, ARRAY_SIZE(scheduler_tasks), 2500)
{}

void AsatCopter::setup(void) {
    AP_Param::load_all();

	motors.init(); // στελνω MIN THROTTLE

	scheduler.init(); // prepei o scheduler na exei mia init kai mia loop

	gps.init(); // arxikopoihsh gps

	startup_INS_ground(); // ahrs initialization - gyro - accelerometer - magnetometer

	battery.init(); // for power Module of pixhawk 6X

	barometer.init(); // initialise barometer
	barometer.calibrate(); 
    
	rc_handler.init();
    
	notifier.init();

	system_initialised = true;
}

void AsatCopter::loop() {
	scheduler.loop(); // Από εδώ ξεκινούν όλα: fast_loops , slower loops
}

void AsatCopter::fast_loop() {
    read_AHRS();                 // στάση

    mode_stabilize.run();        // στόχοι από πιλότο
    attitude_control.update();   // PID → roll/pitch/yaw/throttle - edw ginetai to motors.set()
    motors.update();             // mixer + PWM
    
	rc_handler.update();

	SwitchPos mode_switch = rc_handler.get_mode_channel().get_switch_pos();

	if (sw == SwitchPos::HIGH) {
		// Είσαι σε AUTO mode
	} else {
		// Είσαι σε MANUAL (Stabilize) mode
	}
	
}

void AsatCopter::startup_INS_ground()
{
	ins.init(scheduler.get_loop_rate_hz()); // Warm up and calibrate gyro offsets
	ahrs.init(); // initialise ahrs (may push imu calibration into the mpu6000 if using that device).
	ahrs.reset(); // reset ahrs including gyro bias
}

void AsatCopter::read_AHRS(void)
{
	ahrs.update(true);
}

void AsatCopter::read_rc()
{   
	uint32_t now_ms = AP_HAL::millis();

	if (sbus.update()) {
		last_rc_update_ms = now_ms;
		rc_failsafe = sbus.is_failsafe();
    }

	if (now_ms - last_rc_update_ms > RC_WAIT_TIME) {
		rc_failsafe = true;
	}

	update_arming();
	
}

void AsatCopter::update_notify()
{
	notifier.update();
}

void AsatCopter::update_battery()
{
	battery.read();
}

void AsatCopter::update_baro()
{
	barometer.update();
}

void AsatCopter::update_arming(){
    uint16_t throttle_pwm = sbus.get_channel(2); // Κανάλι 3 (Throttle)
    uint16_t arm_switch_pwm = sbus.get_channel(4); // Κανάλι 5 (Διακόπτης Arm)

    bool arm_switch_on = (arm_sw_pwm > 1700);
    bool throttle_low = (throttle_pwm < 1050);

}

AP_HAL_MAIN_CALLBACKS(&asatcopter); 

// με αυτο το callback στην ουσια βαζω υπευθυνη την AsatCopter class να τρεχει 
// trexei prwta to setup ths kai meta to loop