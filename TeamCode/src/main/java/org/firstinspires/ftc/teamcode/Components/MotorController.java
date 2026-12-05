package org.firstinspires.ftc.teamcode.Components;


import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import static java.lang.Math.abs;
import static java.lang.Math.atan2;
import static java.lang.Math.cos;
import static java.lang.Math.min;
import static java.lang.Math.sin;
import static java.lang.Math.sqrt;

import java.lang.reflect.Array;
import java.util.Arrays;

// this provides control of a dc motor
public class MotorController {
    private final DcMotorEx motor;
	private double power = 0.f;
	public MotorController(HardwareMap hardwareMap, String name, DcMotorSimple.Direction direction){
		// DC Motor EX allows for setVelocity and PIDF support
		motor = (DcMotorEx)hardwareMap.get(DcMotorEx.class, name);
		motor.setDirection(direction);
		motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
	}
	public DcMotorEx getMotor() {
		return this.motor;
	}
	public void set_mode(DcMotor.RunMode mode){
		motor.setMode(mode);
	}
	public DcMotor.RunMode getMode(){
		return motor.getMode();
	}
	// returns rads/sec
	public double getVelocity(){
		return motor.getVelocity(AngleUnit.RADIANS);
	}
	public double getRawVelocity() {
		return motor.getVelocity();
	}
	// set velocity in rads/sec
	public void setVelocity(double velocity){
		// avoid problems with writing a NaN to the motors
		if(velocity!=Double.NaN)
			motor.setVelocity(velocity, AngleUnit.RADIANS);	
	}
	// gets last power that was written to the motor
	// DEPRECATED
	public double getPower(){return this.power;}
	// set power as a percentage
	// DEPRECATED
	public void setPower(double power) { motor.setPower(power); this.power=power;}
	public void setPIDF(float p, float i, float d, float f){
		motor.setVelocityPIDFCoefficients(p, i, d, f);
	}
	// get current returns in Amps
	public double getCurrent() { return motor.getCurrent(CurrentUnit.AMPS); }
	public double getCurrent(CurrentUnit unit) { return motor.getCurrent(unit); }
	// returns the new state of the motor
	public boolean toggleDisable(){
		boolean enabled = motor.isMotorEnabled();
		if(enabled){
			motor.setMotorDisable();
			return false;
		}else{
			motor.setMotorEnable();
			return true;
		}
	}
	// does not hard stop
	public void stop(){
		motor.setVelocity(0);
	}
	// returns if is disabled
	public boolean isDisabled(){
		return !motor.isMotorEnabled();
	}
	
}

