package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import static java.lang.Math.abs;
import static java.lang.Math.atan2;
import static java.lang.Math.cos;
import static java.lang.Math.max;
import static java.lang.Math.min;
import static java.lang.Math.sin;
import static java.lang.Math.sqrt;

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
    MotorController launch_motor;
    // we have 2 motors for the intake motor. 
    // There is a left side motor and right side motor.
    // If they go the wrong direction, change the motor direction on initialization
    MotorController intakeMotorL;
    MotorController intakeMotorR;   
    MotorController shieldMotor;
    ServoController launch_servo;

    SHIELD_STATE shield_state = SHIELD_STATE.CLOSED;
    LAUNCH_STATE launcherState = LAUNCH_STATE.IDLE;
    public Launcher(HardwareMap hardwareMap) {
        launch_motor = new MotorController(hardwareMap, "launch_motor", DcMotorSimple.Direction.REVERSE);
        intakeMotorL = new MotorController(hardwareMap, "intakeL", DcMotorSimple.Direction.REVERSE);
        intakeMotorR = new MotorController(hardwareMap, "intakeR", DcMotorSimple.Direction.FORWARD);
        //                                                           ^^^^ Change this if the motors fight each other
        shieldMotor = new MotorController(hardwareMap, "shield", DcMotorSimple.Direction.FORWARD);
        launch_servo = new ServoController(hardwareMap, "launch_servo", DcMotorSimple.Direction.FORWARD, 1.5*Math.PI);
        
    }

    public void launch_ball(){
        raiseSheild();
        launcherState = LAUNCH_STATE.OPENING_SHIELD;
    }
    
    public void startReverseFeed(){
        intakeMotorL.setVelocity(-Configuration.INTAKE_SPEED);
        intakeMotorR.setVelocity(-Configuration.INTAKE_SPEED);
    }

    public void startForwardFeed(){
        intakeMotorL.setVelocity(Configuration.INTAKE_SPEED);
        intakeMotorR.setVelocity(Configuration.INTAKE_SPEED);
    }

    public void raiseShield(){
        shieldMotor.setVelocity(Math.PI/4);  
        shield_state = SHEILD_STATE.OPENING;
    }
    public void closeShield(){
        shieldMotor.setVelocity(-Math.PI/4);
        shield_state = SHIELD_STATE.CLOSING;
    }
    public SHIELD_STATE getSheildState(){
        return shield_state;
    }
    public void disableFeeder(){
        intakeMotorL.stop();
        intakeMotorR.stop();
    }
    
    public void update(Telemetry telemetry){
        if(detect_endstop(shieldMotor)){
            if(shield_state == SHIELD_STATE.OPENING){
                sheildMotor.stop();
                shield_state = SHIELD_STATE.OPEN;
            }
            if(shield_state == SHIELD_STATE.CLOSING){
                sheildMotor.stop();
                shield_state = SHIELD_STATE.CLOSED;
            }
        }
        switch (launcherState) {
            case OPENING_SHIELD:
                if(shield_state == SHIELD_STATE.OPEN){
                    launcherState = LAUNCH_STATE.MOVING_SERVO;
                    launch_servo.setPosition(Math.PI/2);
                }
                break;
            case MOVING_SERVO:
                
                if(abs(launch_servo.getPosition()-(Math.PI/2)) >= Math.PI/4){
                    launch_servo.setPosition(0);
                    closeShield();
                    launcherState = LAUNCH_STATE.RESETTING;
                }
                break;
            case RESETTING:
                if(launcherState == SHIELD_STATE.CLOSED){
                    
                }
            default:
                break;
        }
    }

    private boolean detect_endstop(MotorController motor){
        if(motor.getCurrent(CurrentUnit.AMPS)>=Configuration.ENDSTOP_THRESHOLD_CURRENT){
            return true;
        }
        return false;
    }
};