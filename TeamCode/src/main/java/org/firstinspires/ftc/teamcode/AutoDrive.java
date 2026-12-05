package org.firstinspires.ftc.teamcode;

// imports for the virual class for the opmode
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
// robot movement
import org.firstinspires.ftc.teamcode.robot.Movement;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import com.qualcomm.robotcore.hardware.Gamepad;

import static java.lang.Math.abs;

import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import com.qualcomm.robotcore.util.ElapsedTime;

// managers
import org.firstinspires.ftc.teamcode.managers.InputManager;
import org.firstinspires.ftc.teamcode.managers.TransformManager;
//needed when we initialize the transform manager
import org.firstinspires.ftc.teamcode.util.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.teamcode.util.Configuration;


@Autonomous
public class AutoDrive extends LinearOpMode {
    public Movement robotMovement;
    public Launcher launcher;
    public GoBildaPinpointDriver odo; // Declare OpMode member for the Odometry Computer

    @Override
    public void runOpMode() {
        robotMovement = new Movement(hardwareMap); // Pass the ability to interact with hardware
        launcher = new Launcher(hardwareMap);
		while (opModeInInit()) {
            telemetry.addData("Status", "Ready to Start");
            telemetry.update();
        }
        IMU imu=hardwareMap.get(IMU.class,"imu");
        odo = hardwareMap.get(GoBildaPinpointDriver.class,"odo");
		TransformManager.getInstance().init(odo, imu);
		InputManager.getInstance().init(gamepad1, gamepad2);
        ElapsedTime drive_time = new ElapsedTime();
        drive_time.reset();
        if (opModeIsActive()) {
            drive_time.reset();
            while(drive_time.seconds()<Configuration.AUTO_TIME) {
                TransformManager.getInstance().updateOdo();
                robotMovement.setMovementVector(new VectorF(-0.5f, 0.f));
                robotMovement.UpdateRobot(telemetry);
            }
            drive_time.reset();
            while(drive_time.seconds()<4.0) {
                robotMovement.setMovementVector(new VectorF(0, 0));
                TransformManager.getInstance().updateOdo();
                robotMovement.UpdateRobot(telemetry);
            }
            /* drive_time.reset();
            while(drive_time.seconds()<0.2) {
                TransformManager.getInstance().updateOdo();
                robotMovement.setMovementVector(new VectorF(0.5f, 0.f));
                robotMovement.UpdateRobot(telemetry);
            } */
            TransformManager.getInstance().updateOdo();
            robotMovement.setMovementVector(new VectorF(0.f, 0.f));
            robotMovement.UpdateRobot(telemetry);
            //while(drive_time.seconds()<12.0);
            //robotMovement.setMovementVector(new VectorF(-(float)0.5, 0));
            //robotMovement.UpdateRobot(telemetry);
            //while(drive_time.seconds()<14.0);
            //robotMovement.setMovementVector(new VectorF(0, 0));
            //robotMovement.UpdateRobot(telemetry);
        }
        return;
    }
}