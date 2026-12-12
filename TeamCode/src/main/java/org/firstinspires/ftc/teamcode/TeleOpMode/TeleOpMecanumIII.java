package org.firstinspires.ftc.teamcode.TeleOpMode;


import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.HiveCalc;




/**
 * WELCOME TO THE AUTO ROTATE EXERCISE!! o(╹ڡ╹ )
 * Much of this code is written for you! The parts that need completion are underlined in yellow. Dotted lines are optional.
 * Please reach out if there's any questions.
 * @Author m-miha on GitHub.
 * @Email mjm2442@colubmia.edu
 */

/**
 * For this exercise, you'll be implementing an autorotation system in TeleOp. In this case,
 * the robot should always be oriented towards the blue hives regardless of where the driver
 * is. This will involve doing some basic trigonometry, and a basic
 * proportional derivative controller. The derivative part is an optional challenge.
 */
@TeleOp(name = "THE SUPERCOOL ROBOT THAT DEFINITELY WORKS")
public class TeleOpMecanumIII extends OpMode {

    private DcMotor leftDriveB = null;
    private DcMotor leftDriveF = null;
    private DcMotor rightDriveB = null;
    private DcMotor rightDriveF = null;
    private HiveCalc.Alliance alliance =
            HiveCalc.Alliance.RED;

    private boolean autoAimEnabled = false;
    private boolean previousAimButton = false;

    private Pose shootingPose;

    private long shooterReadySince = 0;

    private boolean readyToShoot = false;

    private static final double HEADING_TOLERANCE =
            Math.toRadians(3);

    private static final double POSITION_TOLERANCE = 0.5;

    private static final double RPM_TOLERANCE = 75;


    /**
     * Our Follower object tracks our rotation and heading on the field. This information is
     * represented as a Pose, which consists of an X, Y, and heading value (rotation) in radians.
     */
    private Follower follower;

    /**
     * For simplicity's sake, there will only be one pose we want to lock on to, which is the center of the two
     * blue hives listed below as targetPose.
     */
    private final Pose targetPose = new Pose(78, 73, 0); //heading arbitrary

    /**
     * PID constants that we'd tune on a real robot.
     */
    private final double kP = 0.2;
    private final double kD = 0.0001;

    private double lastError;

    private double lastRuntime;

    DcMotor transfer;
    DcMotor intake;
    DcMotorEx shooter;


    boolean checkingIntake = false;

    double targetRPM = 0;
    double actualRPM = 0;
    double targetTPS = 0;

    boolean shooterEnabled = false;

    final double TICKS_PER_REV = 103.8;



    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(10, 10, 0));


        transfer = hardwareMap.get(DcMotor.class, "transfer");
        intake = hardwareMap.get(DcMotor.class, "intake");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        leftDriveB = hardwareMap.get(DcMotor.class, "left_drive_b");
        leftDriveF = hardwareMap.get(DcMotor.class, "left_drive_f");
        rightDriveB = hardwareMap.get(DcMotor.class, "right_drive_b");
        rightDriveF = hardwareMap.get(DcMotor.class, "right_drive_f");
        leftDriveF.setDirection(DcMotor.Direction.FORWARD);
        leftDriveB.setDirection(DcMotor.Direction.FORWARD);
        rightDriveB.setDirection(DcMotor.Direction.REVERSE);
        rightDriveF.setDirection(DcMotor.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setVelocityPIDFCoefficients(10,0 ,0, 12); // Remember to change this as these are placeholders
        telemetry.addData("Aww shit here we go again...(Read this in a CJ voice)", "Initialized");
    }

    @Override
    public void start(){
        resetRuntime();
        lastRuntime = getRuntime();
        lastError = 0;
    }

    @Override
    public void loop() {

        follower.localizer.update();
        Pose pose = follower.pose();

        double robotX = pose.x();
        double robotY = pose.y();

        /**
         * We want to ask: How far does my robot have to rotate in order to face the blue hive? In order to do this, we need to take the difference between
         * the angle our robot should be facing, and the angle our robot is currently facing.
         *
         * If we can establish a triangle from our robot to the blue hive, we can use tangent (specifically tangent inverse) to find the angle!
         */

        // Define the x and y distance between our target pose (the blue hive) and the robot.
        // You'll need the .x() and .y() methods that belong to Pose objects.
        double deltaX =
                targetPose.x() - pose.x()
                ;
        double deltaY =
                targetPose.y() - pose.y()
                ;

        // With the x and y lengths of our triangle, find the angle we need in order to face the blue hive.
        // You'll need Math.atan2(y, x), an inverse tangent method.
        double desiredAngle =
                Math.atan2(deltaY, deltaX)
                ;

        // Our error is the difference between our desired angle and our current heading.
        // You'll need the .heading() method that belongs to Pose objects.
        double error =
                desiredAngle - pose.heading()
                ;

        /**
         * This code ensures we never rotate the long way around the unit circle to get to our angle.
         */
        if (error > Math.PI) {
            error -= 2 * Math.PI;
        } else if (error < -Math.PI) {
            error += 2 * Math.PI;
        }


        /**
         * Now that we know our error, we need to use it to actually apply power to our motors,
         * through a proportional derivative controller.
         */
        // The proportional term is our constant kP multiplied by our error.
        double pTerm =
                kP * error
                ;

        double dTerm;
        dTerm = 0; // stays 0 unless you do the derivative challenge below.
        double currentRuntime = getRuntime();

        /**
         * OPTIONAL CHALLENGE: the derivative term is the rate of change of our error times kD.
         * dT is the time since the last loop, and the change in error is (error - lastError).
         */
        double dT =
                currentRuntime - lastRuntime
                ;
        dTerm =
                kD * (error - lastError)/dT
        ;


        double rotate = pTerm + dTerm;
        drive(-rotate);

        double redDistance = HiveCalc.getDistance(robotX, robotY, HiveCalc.Alliance.RED);
        double blueDistance = HiveCalc.getDistance(robotX, robotY, HiveCalc.Alliance.BLUE);

        if (shooterEnabled){
            targetTPS = HiveCalc.rpmToTPS(targetRPM);
            shooter.setVelocity(targetRPM);
        } else {
            shooter.setVelocity(0);
        }

        actualRPM = HiveCalc.tpsToRPM((shooter.getVelocity()));
        lastError = error;
        lastRuntime = currentRuntime;

        telemetry.addData("X (in)", robotX);
        telemetry.addData("Y (in)", robotY);
        telemetry.addData("Heading (rad)", pose.heading());
        telemetry.addData("Distance from Red Hive" , redDistance);
        telemetry.addData("Distance from Blue Hive" , blueDistance);
        telemetry.update();
    }

    /**
     * Drives the robot field-centric with our calculated rotation power.
     * @param rotate our calculated rotation power
     */
    public void drive(double rotate) {
        double fieldX = gamepad1.left_stick_x;   // right on field
        double fieldY = -gamepad1.left_stick_y;  // forward on field
        double heading = follower.pose().heading();


        double drive  = fieldX * Math.cos(heading)
                + fieldY * Math.sin(heading);
        double strafe = fieldX * Math.sin(heading)
                - fieldY * Math.cos(heading);

        double fLeftPow  = drive + rotate + strafe;
        double bLeftPow  = drive + rotate - strafe;
        double fRightPow = drive - rotate - strafe;
        double bRightPow = drive - rotate + strafe;


        double scale = Math.max(1.0, Math.max(
                Math.max(Math.abs(fLeftPow), Math.abs(bLeftPow)),
                Math.max(Math.abs(fRightPow), Math.abs(bRightPow))
        ));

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
        if((gamepad1.leftTriggerWasPressed())){

            intake.setPower(-1.0);
            transfer.setPower(1.0);
        }
        if((gamepad1.leftBumperWasPressed())){

            intake.setPower(0.0);
            transfer.setPower(-1.0);
        }



        leftDriveF.setPower(fLeftPow / scale);
        leftDriveB.setPower(bLeftPow / scale);
        rightDriveF.setPower(fRightPow / scale);
        rightDriveB.setPower(bRightPow / scale);





    }
}

