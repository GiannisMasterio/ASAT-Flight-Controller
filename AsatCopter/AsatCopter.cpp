#include "AsatCopter.h"

const AP_HAL::HAL& hal = AP_HAL::get_HAL(); // GLOBAL Hal Instance to talk with hardware 
AsatCopter asatcopter;

AsatCopter::AsatCopter(void) {}

void AsatCopter::init(void) {

	esc_telem.init(); // Initialize the ESC telemetry
	battery.init(); // initialise battery monitor
	barometer.init(); // initialise barometer

	barometer.set_log_baro_bit(MASK_LOG_IMU); // read Baro pressure at ground
	barometer.calibrate(); 

	gps.init();
	startup_INS_ground();

	motors->output_min();

	initialised = true;
}

void AsatCopter::loop() {
	scheduler.loop(); // Από εδώ ξεκινούν όλα: fast_loop, PIDs, motors!
}

void AsatCopter::read_AHRS(void)
{
	ahrs.update(true);
}

void AsatCopter::startup_INS_ground()
{
	
	ahrs.init(); // initialise ahrs (may push imu calibration into the mpu6000 if using that device).

	ins.init(scheduler.get_loop_rate_hz()); // Warm up and calibrate gyro offsets

	ahrs.reset(); // reset ahrs including gyro bias
}

AP_HAL_MAIN_CALLBACKS(&asatcopter); 

// με αυτο το callback στην ουσια βαζω υπευθυνη την AsatCopter class να τρεχει 
// trexei prwta to setup ths kai meta to loop