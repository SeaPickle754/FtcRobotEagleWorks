package org.firstinspires.ftc.teamcode;

// imports for the virual class for the opmode
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// robot movement
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.Movement;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import com.qualcomm.robotcore.hardware.Gamepad;

// managers
import org.firstinspires.ftc.teamcode.managers.InputManager;
import org.firstinspires.ftc.teamcode.managers.TransformManager;
//needed when we initialize the transform manager
import org.firstinspires.ftc.teamcode.util.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.IMU;

enum FEEDER_MODE {
	STOP,
	FORWARD,
	REVERSE,
};

@TeleOp
public class ManualDrive extends LinearOpMode {
    private Movement robotMovement;
    private Launcher launcher;
    private GoBildaPinpointDriver odo; // Declare OpMode member for the Odometry Computer
    private boolean manuallyRaised = false;
    private FEEDER_MODE feeder = FEEDER_MODE.STOP;
	@Override
    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        Telemetry telemetry = new MultipleTelemetry(
                this.telemetry,
                dashboard.getTelemetry()
        );
//        launcher=new Launcher(hardwareMap);
        robotMovement = new Movement(hardwareMap); // Pass the ability to interact with hardware
        launcher = new Launcher(hardwareMap);
        //        robotSensors = new Sensors(
//                hardwareMap);
        // Wait until the play button is pressed
        
		while (opModeInInit()) {
            telemetry.addData("Status", "Ready to Start");
            telemetry.update();
        }
        IMU imu=hardwareMap.get(IMU.class,"imu");
        odo = hardwareMap.get(GoBildaPinpointDriver.class,"odo");
		TransformManager.getInstance().init(odo, imu);
		InputManager.getInstance().init(gamepad1, gamepad2);
        // wait until we start to init some launcher stuff
        waitForStart();
        launcher.spin_up_launcher();
        // make sure this is up
        launcher.raisePollenFlicker();
		while (opModeIsActive()) {
        	TransformManager.getInstance().updateOdo();
        	send_odo_telemetry();
            launcher.update(telemetry);
            update_movement();
            

            Gamepad gamepad1 = InputManager.getInstance().getGamepad1();
            // do inputs
            update_inputs(gamepad1);
            
			telemetry.update();

		}
    }
    private void update_movement() {
    	robotMovement.updateMovementFromSticks();
    	robotMovement.UpdateRobot(telemetry);
    }
    private void send_odo_telemetry() {
    	telemetry.addData("Odo X", TransformManager.getInstance().odo_getPositionX());
    	telemetry.addData("Odo Y", TransformManager.getInstance().odo_getPositionY());
    	telemetry.addData("Odo Heading", TransformManager.getInstance().odo_getOrientation());
    }
    private void update_inputs(Gamepad gamepad1){
        // resetting heading
        if(gamepad1.startWasPressed()){
            TransformManager.getInstance().resetOdo();
        }
        if(gamepad1.bWasPressed()){
            launcher.toggleNectar();
        }
        // launch ball 
        if(gamepad1.right_trigger>=0.2){
            // this doesnt work if it is in the process of launching already
            launcher.launch_ball();
        } else {
            // this kinda sucks
            launcher.reset_launcher();
        }
        
        // manual sheild raising
        if(gamepad1.left_trigger>=0.2){
            launcher.raiseShield();
            manuallyRaised = true;
        }
        // manual shield lowering
        if(gamepad1.left_trigger<=0.2 && manuallyRaised){
            manuallyRaised = false;
            launcher.closeShield();
        }

		// feeder
		boolean rightPressed = gamepad1.rightBumperWasPressed();
		boolean leftPressed = gamepad1.leftBumperWasPressed();

		if (gamepad1.left_bumper && gamepad1.right_bumper) {
			feeder = FEEDER_MODE.STOP;
		} else if (gamepad1.left_bumper) {
			feeder = FEEDER_MODE.REVERSE;
		} else if (rightPressed) {
			feeder = (feeder == FEEDER_MODE.FORWARD) ? FEEDER_MODE.STOP : FEEDER_MODE.FORWARD;
		}
		if(feeder == FEEDER_MODE.REVERSE && !gamepad1.left_bumper){
			feeder = FEEDER_MODE.STOP;
		}
		switch (feeder) {
			case REVERSE:
				launcher.startReverseFeed();
				break;
			case FORWARD:
				launcher.startForwardFeed();
				break;
			case STOP:
				launcher.disableFeeder();
				break;
		}
				

		if(gamepad1.yWasPressed()){
            robotMovement.toggleFieldCentric();
        }
        
        if(gamepad1.aWasPressed()){
            launcher.lowerPollenFlicker();
        }
        else if(gamepad1.aWasReleased()){
            launcher.raisePollenFlicker();
        }
		if(gamepad1.xWasPressed()){
			launcher.reset_launcherPID();
		}
    }
}
