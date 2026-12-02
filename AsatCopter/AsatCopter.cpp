AsatCopter::AsatCopter(void) {
	channel_roll = new RC_Channel(0);
	channel_pitch = new RC_Channel(1);
	channel_yaw = new RC_Channel(2);
	attitude_control = new ASAT_AttitudeControl();
	pos_control = new ASAT_PosControl();
}