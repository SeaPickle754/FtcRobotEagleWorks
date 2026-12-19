package org.firstinspires.ftc.teamcode.util;

import com.acmerobotics.dashboard.config.Config;

@Config
public class Configuration {
	// multipliers for driving and turning
	// stick sensitivity
	public static double TURN_SCALE=1.f;
	public static double DRIVE_SCALE=1.f;
	
	// motor RPM for movement/flywheel motors
	public static double MOTOR_RPM=6000.0;

	public static double GEAR_RATIO=1.0/20.0;

	public static double MOTOR_RPS=(MOTOR_RPM/60.0)*GEAR_RATIO;
    
    public static double DRIVE_ACCELERATION=5.0/2.0;
    
    //ODO X and Y offsets
    public static double OFFSET_Y = 10;
    public static double OFFSET_X = 10;
    // PID for launcher
    public static double LAUNCHER_PID_P=4.5;
    public static double LAUNCHER_PID_I=0.1;
    public static double LAUNCHER_PID_D=0.0;
	public static double LAUNCHER_PID_F=14.0;

	// Auto
	public static double AUTO_TIME = 0.6;
	// LAUNCHER CONSTANTS
	// ================================================================
	// Current drawn by launcher flywheel motor when it is
	// stalled on an endstop. 
	public static double ENDSTOP_THRESHOLD_CURRENT = 7.7; // A
	// 1:FLYWHEEL_GEAR_RATIO
	// eg. if FLYWHEEL_GEAR_RATIO was 5 then gearbox is 5:1

	public static double FLYWHEEL_GEAR_RATIO = 3.0;
	public static double FLYWHEEL_JOYSTICK_INFLUENCE = 0.25;
	public static double NECTAR_LAUNCH_SPEED = 25.7;
	public static double POLLEN_LAUNCH_SPEED = 19.2;
	public static double LAUNCHER_FEED_SPEED = 1.0/3.0;
	
	public static double LAUNCH_MULTIPLIER = 1.0;

	public static double INTAKE_SPEED = 7.0*Math.PI;
	// Launcher Servo Positions
    public static double SERVO_START_POSITION = 0.4;
	public static double SERVO_END_POSITION = 0.2;
	// pollen flicker positions
	public static double FLICKER_LOWER_POS = Math.PI/2;
	public static double FLICKER_HIGHER_POS = 0;
}
