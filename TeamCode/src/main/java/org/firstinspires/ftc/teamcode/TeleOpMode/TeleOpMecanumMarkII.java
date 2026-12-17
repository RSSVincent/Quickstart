package org.firstinspires.ftc.teamcode.TeleOpMode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;


import org.firstinspires.ftc.teamcode.PositStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Mark II")
public class TeleOpMecanumMarkII extends OpMode {

    private Follower follower;

    DcMotor transfer;
    DcMotor intake;
    DcMotor shooter;

    boolean checkingIntake = false;
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor leftDriveB = null;
    private DcMotor leftDriveF = null;
    private DcMotor rightDriveB = null;
    private DcMotor rightDriveF = null;
    double noPower = 0.0;
    double stopTime;
    double delayOn = 300;
    double deloyOff = 550;

    double shooterPower = 0.0;

    boolean currentShooter = false;



    private DrivePowers powers;

    @Override
    public void init() {

        transfer = hardwareMap.get(DcMotor.class, "transfer");
        intake = hardwareMap.get(DcMotor.class, "intake");
        shooter = hardwareMap.get(DcMotor.class, "flywheel");
        leftDriveB = hardwareMap.get(DcMotor.class, "left_drive_b");
        leftDriveF = hardwareMap.get(DcMotor.class, "left_drive_f");
        rightDriveB = hardwareMap.get(DcMotor.class, "right_drive_b");
        rightDriveF = hardwareMap.get(DcMotor.class, "right_drive_f");
        leftDriveF.setDirection(DcMotor.Direction.FORWARD);
        leftDriveB.setDirection(DcMotor.Direction.FORWARD);
        rightDriveB.setDirection(DcMotor.Direction.REVERSE);
        rightDriveF.setDirection(DcMotor.Direction.REVERSE);
        telemetry.addData("Aww shit here we go again...(Read this in a CJ voice)", "Initialized");
        // --- POSITION TRACKING (Pinpoint, through Pedro) ---
// Constants.create builds the follower using your tuned Pedro settings,
// including the Pinpoint. (Python: follower = make_follower(hardware_map))
        follower = Constants.create(hardwareMap);

// Tell Pedro where the robot is RIGHT NOW. Put the robot exactly here
// before pressing INIT: x inches, y inches, heading in radians.
        follower.setPose(new Pose(10, 10, Math.toRadians(0)));
        VincentPanelsDrawing.init();     // set up the Panels field view

    }



    @Override
    public void loop() {

        /*if (gamepad1.dpadUpWasPressed()) {
            shooterPower += 0.2;
        }
        if (gamepad1.dpadDownWasPressed()) {
            shooterPower -= 0.2;
        }
        if ((gamepad1.xWasPressed())) {
            intake.setPower(-1.0);
        } else if (gamepad1.bWasPressed()) {
            intake.setPower(0.0);
        }
        if ((gamepad1.aWasPressed())) {
            transfer.setPower(-0.33);
        } else if (gamepad1.yWasPressed()) {
            transfer.setPower(0.0);
        }

        if ((gamepad1.rightTriggerWasPressed() && shooterPower > 0)) {
            transfer.setPower(1.0);
            shooter.setPower(shooterPower);
        }*/

        if((gamepad1.bWasPressed())) {
            boolean temp = false;
            if(checkingIntake == false){
                intake.setPower(-1.0);
                temp = true;
            }
            else if(checkingIntake == true){
                intake.setPower(0.0);
                temp = false;
            }
            checkingIntake = temp;
            transfer.setPower(-1.0);
        }
        if((gamepad1.rightBumperWasPressed())){
            intake.setPower(-1.0);
            transfer.setPower(1.0);
        }
        if((gamepad1.leftBumperWasPressed())){
            shooter.setPower(0.65);
            intake.setPower(0.0);
            transfer.setPower(-1.0);
        }
        if(gamepad1.dpadUpWasPressed()){
            shooterPower += 0.05;
            shooter.setPower(shooterPower);
        }
        if(gamepad1.dpadDownWasPressed()){
            shooterPower -= 0.05;
            shooter.setPower(shooterPower);
        }





        double leftPower;
        double rightPower;

        double drive = -gamepad1.left_stick_y;   // Y-axis for forward/back
        double turn = gamepad1.right_stick_x;   // X-axis for rotation
        double strafe = gamepad1.left_stick_x;   // X-axis for strafing

        // Mecanum power calculation (arcade mode)
        double fLeftPow = Range.clip(drive + turn + strafe, -1, 1);
        double bLeftPow = Range.clip(drive + turn - strafe, -1, 1);
        double fRightPow = Range.clip(drive - turn - strafe, -1, 1);
        double bRightPow = Range.clip(drive - turn + strafe, -1, 1);

        // Set motor powers
        leftDriveF.setPower(fLeftPow);
        leftDriveB.setPower(bLeftPow);
        rightDriveF.setPower(fRightPow);
        rightDriveB.setPower(bRightPow);


        telemetry.addData("Current Shooting Power", shooter.getPower());
        telemetry.addData("Intake Direction" , intake.getPower());
        telemetry.addData("Transfer Current Direction" , transfer.getPower());
        telemetry.update();
        // --- READ THE ROBOT'S POSITION ---
// This asks the Pinpoint for a new reading. Do NOT call follower.update()
// in this file: that one drives the motors and would fight your stick code.
        follower.localizer.update();
        Pose pose = follower.pose();
        VincentPanelsDrawing.drawRobot(pose);   // draw the robot at its current position
        VincentPanelsDrawing.update();          // send the picture to Panels

        double robotX = pose.x();                          // inches
        double robotY = pose.y();                          // inches
        double robotHeadingDeg = Math.toDegrees(pose.heading());  // radians -> degrees

        telemetry.addData("Robot X (in)", "%.2f", robotX);
        telemetry.addData("Robot Y (in)", "%.2f", robotY);
        telemetry.addData("Robot Heading (deg)", "%.1f", robotHeadingDeg);


    }
}