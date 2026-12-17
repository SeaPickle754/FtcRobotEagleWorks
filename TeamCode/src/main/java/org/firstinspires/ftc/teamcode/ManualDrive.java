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


@TeleOp
public class ManualDrive extends LinearOpMode {
    public Movement robotMovement;
    public Launcher launcher;
    GoBildaPinpointDriver odo; // Declare OpMode member for the Odometry Computer
    boolean manuallyRaised = false;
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
		boolean is_reset_heading = false;
        boolean is_toggle_FC = false;
		boolean is_toggle_nectar = false; 
		while (opModeIsActive()) {
        	TransformManager.getInstance().updateOdo();
        	send_odo_telemetry();
            launcher.update(telemetry);
            update_movement();
            // 
            Gamepad gamepad1 = InputManager.getInstance().getGamepad1();
            // resetting heading
            if(is_reset_heading == false &&
            		gamepad1.start) {
            	is_reset_heading =true;
            	// reset odo
            	TransformManager.getInstance().resetOdo();
            }
            if(is_reset_heading == true && !gamepad1.start) {
            	is_reset_heading=false;
            }

			if(gamepad1.b && is_toggle_nectar == false){
				is_toggle_nectar = true;
				launcher.toggleNectar();
			}
			if(!gamepad1.b && is_toggle_nectar == true){
				is_toggle_nectar = false;
			}
            // launch ball 
            if(gamepad1.right_trigger>=0.2){
                // this doesnt work if it is in the process of launching already
                launcher.launch_ball();
            } else {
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
            if(gamepad1.left_bumper){
                launcher.startReverseFeed();
            }
            else if(gamepad1.right_bumper){
                launcher.startForwardFeed();
            }
            // if both the inputs are the same, then disable the feeder.
            if(gamepad1.right_bumper==
                gamepad1.left_bumper){
                    launcher.disableFeeder();
            }

            if(gamepad1.y && !is_toggle_FC){
                robotMovement.toggleFieldCentric();
                is_toggle_FC = true;
            }
            if(!gamepad1.y && is_toggle_FC){
                is_toggle_FC = false;
            }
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
}
