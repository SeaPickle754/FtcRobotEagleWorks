package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.rev.RevTouchSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.util.Conversion;
import static java.lang.Math.abs;
import static java.lang.Math.atan2;
import static java.lang.Math.cos;
import static java.lang.Math.max;
import static java.lang.Math.min;
import static java.lang.Math.sin;
import static java.lang.Math.sqrt;

import android.text.method.Touch;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.util.Configuration;
import org.firstinspires.ftc.teamcode.util.Conversion;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import org.firstinspires.ftc.teamcode.Components.MotorController;
import org.firstinspires.ftc.teamcode.Components.ServoController;


enum SHIELD_STATE{
        OPEN,
        CLOSED,
        OPENING,
        CLOSING,
};

enum LAUNCH_STATE{
        OPENING_SHIELD,
        MOVING_SERVO,
        RESETTING,
        IDLE,
};
public class Launcher {
    // PID Settings
    private MotorController launch_motor;
    // intake motor just contains one of the other motor controllers (pollenIntake or nectarIntake)
	// and it is switched between them at will depending on the mode.
	// primarily switched through toggleNectar()
    private MotorController intakeMotor = null;
    private MotorController pollenIntake;
	private MotorController nectarIntake;
	private MotorController shieldMotor;
    private Servo launch_servo;
    private TouchSensor shield_limit_button;
    private Servo pollenFlicker;
    // values
	private Boolean isNectar = false;
    private SHIELD_STATE shield_state = SHIELD_STATE.CLOSED;
    private LAUNCH_STATE launcherState = LAUNCH_STATE.IDLE;
    public Launcher(HardwareMap hardwareMap) {
        launch_motor = new MotorController(hardwareMap, "launch_motor", DcMotorSimple.Direction.FORWARD);
        launch_motor.setPIDF((float)Configuration.LAUNCHER_PID_P,(float)Configuration.LAUNCHER_PID_I,(float)Configuration.LAUNCHER_PID_D,(float)Configuration.LAUNCHER_PID_F);
        nectarIntake = new MotorController(hardwareMap, "intake", DcMotorSimple.Direction.REVERSE);
        pollenIntake = new MotorController(hardwareMap, "intake_pollen", DcMotorSimple.Direction.REVERSE);
		shieldMotor = new MotorController(hardwareMap, "shield", DcMotorSimple.Direction.FORWARD);
        shield_limit_button = (TouchSensor)hardwareMap.get(TouchSensor.class, "shield_button");
        // servos
        launch_servo = hardwareMap.get(Servo.class, "launch_servo");    
        pollenFlicker = hardwareMap.get(Servo.class, "pollen_flicker");

		// set intakeMotor based on the predefined variable isNectar
		if(isNectar)
			intakeMotor = nectarIntake;
		else
			intakeMotor = pollenIntake;
    }

    public void launch_ball(){
        launch_servo.setPosition(Configuration.SERVO_END_POSITION);
//        if(launcherState == LAUNCH_STATE.IDLE || launcherState == LAUNCH_STATE.RESETTING){
//            raiseShield();
//            launcherState = LAUNCH_STATE.OPENING_SHIELD;
//        }
    }
	public void spin_up_launcher(){
		if(isNectar){
			launch_motor.setVelocity(Configuration.NECTAR_LAUNCH_SPEED);
		}
		else{
			launch_motor.setVelocity(Configuration.POLLEN_LAUNCH_SPEED);
		}
	}
    public void reset_launcher(){
        launch_servo.setPosition(Configuration.SERVO_START_POSITION);
    }
	public void reset_launcherPID(){
		
        launch_motor.setPIDF((float)Configuration.LAUNCHER_PID_P,(float)Configuration.LAUNCHER_PID_I,(float)Configuration.LAUNCHER_PID_D,(float)Configuration.LAUNCHER_PID_F);
	}
    public void startReverseFeed(){

		intakeMotor.setVelocity(-Configuration.INTAKE_SPEED);
    }

    public void startForwardFeed(){
        intakeMotor.setVelocity(Configuration.INTAKE_SPEED);
    }
    // pollen flicker functions
    public void lowerPollenFlicker(){
        pollenFlicker.setPosition(Configuration.FLICKER_LOWER_POS);
    }

    public void raisePollenFlicker(){
        pollenFlicker.setPosition(Configuration.FLICKER_HIGHER_POS);
    }


	public void toggleNectar(){
		isNectar = !isNectar;
		// update intake motor selection
		// and motor speed for the right type of ball we are shooting this match
		if(isNectar){
			intakeMotor = nectarIntake;
		}else{
			intakeMotor = pollenIntake;
		}
		// this spins it up based on isNectar
		spin_up_launcher();
	}

    public void raiseShield(){
        if(shield_state == SHIELD_STATE.CLOSED || shield_state == SHIELD_STATE.CLOSING){
            shieldMotor.setVelocity(Conversion.power2rads(20, Configuration.MOTOR_RPS));
            shield_state = SHIELD_STATE.OPENING;
        }
    }
    public void closeShield(){
        if(shield_state == SHIELD_STATE.OPEN || shield_state == SHIELD_STATE.OPENING){
            shieldMotor.setVelocity(Conversion.power2rads(-50, Configuration.MOTOR_RPS));
            shield_state = SHIELD_STATE.CLOSING;
        }
		
    }
    public SHIELD_STATE getSheildState(){ 
        return shield_state;
    }
    public void disableFeeder(){
        intakeMotor.stop();
    }
     
    public void update(Telemetry telemetry){
       // shield Motor State Machine
        if(shield_state == SHIELD_STATE.OPENING){
            if (shield_limit_button.isPressed()) {
                shieldMotor.stop();
                shield_state = SHIELD_STATE.OPEN;
            }
        }
        if(shield_state == SHIELD_STATE.CLOSING){
            if(detect_endstop(shieldMotor)){
                shieldMotor.stop();
                shield_state = SHIELD_STATE.CLOSED;
            }
        }
        if(shield_state == SHIELD_STATE.OPEN){
            if(!shield_limit_button.isPressed()){
                shieldMotor.setVelocity(Math.PI/3);
            }
            else{
                shieldMotor.stop();
            }
        }
        
       // launcher state machine
        switch (launcherState) {
           case OPENING_SHIELD:
               if(shield_state == SHIELD_STATE.OPEN){
                   launcherState = LAUNCH_STATE.MOVING_SERVO;
                   launch_servo.setPosition(Configuration.SERVO_START_POSITION);
               }
               break;
           case MOVING_SERVO:
               if(abs(launch_servo.getPosition()-(Math.PI/2.0)) >= Math.PI/4.0){
                   launch_servo.setPosition(Configuration.SERVO_END_POSITION);
                   //                   closeShield();
                   launcherState = LAUNCH_STATE.RESETTING;
               }
               break;
           case RESETTING:
               if(shield_state == SHIELD_STATE.CLOSED){
                   launcherState = LAUNCH_STATE.IDLE;
               }
           default:
               break;
       }
	   updateTelemetry(telemetry);
    }
	// --------------------------------------------------------
    // Privates
    // --------------------------------------------------------
	private void updateTelemetry(Telemetry telemetry){
		// update telemetry for the current mode 
		if(isNectar)
			telemetry.addData("Launcher Mode", "Nectar");
		else
			telemetry.addData("Launcher Mode", "Pollen");
		String shiled_state_str = "";
		switch (shield_state){
			case OPENING:
				shiled_state_str = "OPENING";
				break;
			case OPEN:
				shiled_state_str = "OPEN";
				break;
			case CLOSING:
				shiled_state_str = "CLOSING";
				break;
			case CLOSED:
				shiled_state_str = "CLOSE";
				break;
			default:
				break;
		}

		telemetry.addData("Shield Motor Current(A)", shieldMotor.getCurrent());
        telemetry.addData("Servo Position (Radians)", launch_servo.getPosition());
        telemetry.addData("Servo Position (Normalized)", launch_servo.getPosition() / (1.5 * Math.PI));
        telemetry.addData("Launch Motor Velocity",launch_motor.getVelocity());

        telemetry.addData("ShieldState", shiled_state_str);
        telemetry.addData("Shield Button", shield_limit_button.isPressed());
 
	}

    private boolean detect_endstop(MotorController motor){
        if(motor.getCurrent(CurrentUnit.AMPS)>=Configuration.ENDSTOP_THRESHOLD_CURRENT){
            return true;
        }
        return false;
    }
};
