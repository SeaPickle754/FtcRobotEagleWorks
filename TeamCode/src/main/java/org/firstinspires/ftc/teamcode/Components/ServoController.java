package org.firstinspires.ftc.teamcode.Components;
	

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import static org.firstinspires.ftc.teamcode.util.Misc.Clamp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
// shi don't really work for some reason
// use built in class
public class ServoController {
	private Servo servo;
	private double movementRange;
	public ServoController(HardwareMap hardwareMap, String servo_name, Servo.Direction direction, double movementRange) {
		servo = hardwareMap.get(Servo.class,servo_name);
		servo.setDirection(direction);	
		this.movementRange = movementRange;
	}
	// position in radians between 0 & movementRange rads (usually 3/2*pi or 270 degrees)
	public void setPosition(double position){
		double pos = (double)Clamp(position, 0.0, movementRange);
		pos = pos/movementRange;
		servo.setPosition(pos);
	}
	public double getPosition(){
		return (servo.getPosition()*(movementRange));
	}
	
}
