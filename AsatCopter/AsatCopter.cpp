#include "AsatCopter.h"

const AP_HAL::HAL& hal = AP_HAL::get_HAL(); // GLOBAL Hal Instance to talk with hardware 
AsatCopter asatcopter;

AsatCopter::AsatCopter(void) {}

void AsatCopter::setup(void) {

	scheduler.init();

	gps.init(); // arxikopoihsh gps

	startup_INS_ground(); // ahrs initialization - gyro - accelerometer - magnetometer

	motors.init(); // στελνω MIN THROTTLE

	battery.init(); // for power Module of pixhawk 6X

	barometer.init(); // initialise barometer
	barometer.calibrate(); 
    
	sbus.init();
    
	notifier.init();

	initialised = true;
}

void AsatCopter::loop() {
	scheduler.loop(); // Από εδώ ξεκινούν όλα: fast_loop, PIDs, motors!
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



AP_HAL_MAIN_CALLBACKS(&asatcopter); 

// με αυτο το callback στην ουσια βαζω υπευθυνη την AsatCopter class να τρεχει 
// trexei prwta to setup ths kai meta to loop