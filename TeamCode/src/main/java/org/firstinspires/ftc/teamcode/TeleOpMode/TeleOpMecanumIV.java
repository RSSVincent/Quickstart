
package org.firstinspires.ftc.teamcode.TeleOpMode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "TeleOp Mecanum IV", group = "Competition")

public class TeleOpMecanumIV extends OpMode {

    // ==========================================
    // HARDWARE
    // ==========================================

    private DcMotor leftDriveB;
    private DcMotor leftDriveF;
    private DcMotor rightDriveB;
    private DcMotor rightDriveF;

    private DcMotor intake;
    private DcMotor transfer;
    private DcMotorEx shooter;

    private Follower follower;

    // ==========================================
    // HIVE COORDINATES
    // ==========================================

    private static final double RED_X = 58.0;
    private static final double RED_Y = 72.0;

    private static final double BLUE_X = 84.0;
    private static final double BLUE_Y = 72.0;

    // Height of the selected arch aiming point.
    // Not yet used for ballistic RPM calculations.
    private static final double TARGET_Z = 64.0;

    private enum Alliance {
        RED,
        BLUE
    }

    private Alliance alliance = Alliance.RED;

    private double targetX;
    private double targetY;

    // ==========================================
    // SHOOTER SETTINGS
    // ==========================================

    private double ticksPerRev;

    private double targetRPM = 0;
    private double targetTPS = 0;
    private double actualRPM = 0;

    private boolean shooterEnabled = false;

    // Manual shooter settings.
    // Dpad cycles through these five speeds.

    private final double[] manualRPMLevels = {
            150, 300, 450, 600, 750
    };

    private int manualRPMIndex = 2;

    // ==========================================
    // AUTOMATIC SHOOTER CALIBRATION
    // ==========================================

    // KEEP FALSE UNTIL YOU HAVE TESTED YOUR SHOTS.

    private static final boolean AUTO_RPM_CALIBRATED = false;

    private boolean automaticRPMMode = false;

    private final double[] calibrationDistances = {
            24, 36, 48, 60, 72
    };

    // Placeholder values. Replace with successful
    // measured shots before enabling automatic RPM.

    private final double[] calibrationRPM = {
            300, 400, 500, 600, 700
    };

    // ==========================================
    // AUTOMATIC AIMING
    // ==========================================

    private boolean autoAimEnabled = false;

    private double holdX;
    private double holdY;

    private double desiredHeading;
    private double headingError;

    private double positionError;

    // Heading PD constants.
    // Starting values, tune on the actual robot.

    private static final double HEADING_KP = 0.8;
    private static final double HEADING_KD = 0.02;

    // X/Y position PD constants.

    private static final double POSITION_KP = 0.06;
    private static final double POSITION_KD = 0.002;

    private static final double MAX_POSITION_POWER = 0.30;
    private static final double MAX_ROTATION_POWER = 0.45;

    // ==========================================
    // PID MEMORY
    // ==========================================

    private double lastHeadingError = 0;

    private double lastXError = 0;
    private double lastYError = 0;

    private double lastRuntime = 0;

    // ==========================================
    // SHOOTING READINESS
    // ==========================================

    private boolean readyToShoot = false;

    private long shooterReadySince = 0;

    private static final double HEADING_TOLERANCE =
            Math.toRadians(3);

    private static final double POSITION_TOLERANCE = 1.5;

    private static final double RPM_TOLERANCE = 50;

    private static final long READY_TIME_MS = 300;

    // ==========================================
    // INTAKE
    // ==========================================

    private boolean checkingIntake = false;

    // ==========================================
    // GAMEPAD EDGE DETECTION
    // ==========================================

    private boolean previousAimButton = false;
    private boolean previousAllianceButton = false;
    private boolean previousShooterButton = false;
    private boolean previousAutoRPMButton = false;
    private boolean previousUpButton = false;
    private boolean previousDownButton = false;
    private boolean previousIntakeButton = false;

    // ==========================================
    // INITIALIZATION
    // ==========================================

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        follower.setPose(new Pose(10, 10, 0));

        // Drive motors.

        leftDriveB = hardwareMap.get(
                DcMotor.class, "left_drive_b");

        leftDriveF = hardwareMap.get(
                DcMotor.class, "left_drive_f");

        rightDriveB = hardwareMap.get(
                DcMotor.class, "right_drive_b");

        rightDriveF = hardwareMap.get(
                DcMotor.class, "right_drive_f");

        // Mechanisms.

        intake = hardwareMap.get(
                DcMotor.class, "intake");

        transfer = hardwareMap.get(
                DcMotor.class, "transfer");

        shooter = hardwareMap.get(
                DcMotorEx.class, "shooter");

        // Drive directions.

        leftDriveF.setDirection(DcMotor.Direction.FORWARD);
        leftDriveB.setDirection(DcMotor.Direction.FORWARD);

        rightDriveF.setDirection(DcMotor.Direction.REVERSE);
        rightDriveB.setDirection(DcMotor.Direction.REVERSE);

        // Shooter encoder.

        shooter.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        shooter.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        // Preserve your previous PIDF starting values.
        // These have NOT been experimentally tuned.

        shooter.setVelocityPIDFCoefficients(
                10, 0, 0, 12);

        // Read the encoder resolution from the configured
        // motor type instead of assuming a fixed value.

        ticksPerRev = shooter.getMotorType().getTicksPerRev();

        telemetry.addData("Status", "Initialized");
        telemetry.addData("OpMode", "TeleOp Mecanum IV");

        telemetry.addData("Encoder Ticks/Rev", ticksPerRev);

        telemetry.addData("Alliance", alliance);

        telemetry.update();
    }

    @Override
    public void start() {

        resetRuntime();

        lastRuntime = getRuntime();

        lastHeadingError = 0;
        lastXError = 0;
        lastYError = 0;

    }

    // ==========================================
    // MAIN LOOP
    // ==========================================

    @Override
    public void loop() {

        // ======================================
        // 1. UPDATE PEDROPATHING LOCALIZATION
        // ======================================

        follower.localizer.update();

        Pose pose = follower.pose();

        double robotX = pose.x();
        double robotY = pose.y();

        double robotHeading = pose.heading();

        // ======================================
        // 2. SELECT HIVE
        // ======================================

        boolean allianceButton = gamepad1.x;

        if (allianceButton && !previousAllianceButton) {

            alliance = alliance == Alliance.RED
                    ? Alliance.BLUE
                    : Alliance.RED;

        }

        previousAllianceButton = allianceButton;

        targetX = alliance == Alliance.RED
                ? RED_X : BLUE_X;

        targetY = alliance == Alliance.RED
                ? RED_Y : BLUE_Y;

        // ======================================
        // 3. CALCULATE HIVE DISTANCE
        // ======================================

        double deltaX = targetX - robotX;
        double deltaY = targetY - robotY;

        double distance = Math.hypot(deltaX, deltaY);

        // ======================================
        // 4. CALCULATE DESIRED HEADING
        // ======================================

        desiredHeading = Math.atan2(deltaY, deltaX);

        headingError = normalizeAngle(
                desiredHeading - robotHeading);

        // ======================================
        // 5. LOOP TIMING
        // ======================================

        double currentRuntime = getRuntime();

        double dt = currentRuntime - lastRuntime;

        if (dt <= 0.001) {
            dt = 0.02;
        }

        // ======================================
        // 6. AUTOMATIC AIM TOGGLE
        // ======================================

        boolean aimButton = gamepad1.y;

        if (aimButton && !previousAimButton) {

            autoAimEnabled = !autoAimEnabled;

            if (autoAimEnabled) {

                // Capture current shooting position.

                holdX = robotX;
                holdY = robotY;

                lastXError = 0;
                lastYError = 0;
                lastHeadingError = 0;

            } else {

                shooterReadySince = 0;
                readyToShoot = false;

            }
        }

        previousAimButton = aimButton;

        // ======================================
        // 7. X/Y POSITION PID
        // ======================================

        double fieldX;
        double fieldY;

        double rotationCommand;

        double xError = holdX - robotX;
        double yError = holdY - robotY;

        positionError = Math.hypot(xError, yError);

        if (autoAimEnabled) {

            double xDerivative =
                    (xError - lastXError) / dt;

            double yDerivative =
                    (yError - lastYError) / dt;

            double xPower =
                    POSITION_KP * xError
                            + POSITION_KD * xDerivative;

            double yPower =
                    POSITION_KP * yError
                            + POSITION_KD * yDerivative;

            fieldX = clamp(
                    xPower,
                    -MAX_POSITION_POWER,
                    MAX_POSITION_POWER);

            fieldY = clamp(
                    yPower,
                    -MAX_POSITION_POWER,
                    MAX_POSITION_POWER);

            lastXError = xError;
            lastYError = yError;

        } else {

            fieldX = gamepad1.left_stick_x;
            fieldY = -gamepad1.left_stick_y;

            lastXError = 0;
            lastYError = 0;

        }

        // ======================================
        // 8. HEADING PID
        // ======================================

        double headingDerivative =
                (headingError - lastHeadingError) / dt;

        double headingPower =
                HEADING_KP * headingError
                        + HEADING_KD * headingDerivative;

        if (autoAimEnabled) {

            rotationCommand = -clamp(
                    headingPower,
                    -MAX_ROTATION_POWER,
                    MAX_ROTATION_POWER);

        } else {

            rotationCommand = -gamepad1.right_stick_x;

        }

        lastHeadingError = headingError;

        // ======================================
        // 9. APPLY DRIVETRAIN POWER
        // ======================================

        driveRobot(
                fieldX,
                fieldY,
                rotationCommand,
                robotHeading
        );

        // ======================================
        // 10. MANUAL SHOOTER RPM SELECTION
        // ======================================

        boolean upButton = gamepad1.dpad_up;
        boolean downButton = gamepad1.dpad_down;

        if (upButton && !previousUpButton) {

            manualRPMIndex = Math.min(
                    manualRPMIndex + 1,
                    manualRPMLevels.length - 1
            );

        }

        if (downButton && !previousDownButton) {

            manualRPMIndex = Math.max(
                    manualRPMIndex - 1,
                    0
            );

        }

        previousUpButton = upButton;
        previousDownButton = downButton;

        // ======================================
        // 11. AUTOMATIC RPM MODE
        // ======================================

        boolean autoRPMButton = gamepad1.right_bumper;

        if (autoRPMButton && !previousAutoRPMButton) {

            if (AUTO_RPM_CALIBRATED) {

                automaticRPMMode = !automaticRPMMode;

            }

        }

        previousAutoRPMButton = autoRPMButton;

        // ======================================
        // 12. SHOOTER ENABLE TOGGLE
        // ======================================

        boolean shooterButton = gamepad1.a;

        if (shooterButton && !previousShooterButton) {

            shooterEnabled = !shooterEnabled;

            shooterReadySince = 0;
            readyToShoot = false;

        }

        previousShooterButton = shooterButton;

        // ======================================
        // 13. DETERMINE TARGET RPM
        // ======================================

        double desiredRPM;

        if (automaticRPMMode && AUTO_RPM_CALIBRATED) {

            desiredRPM = calculateRPM(distance);

        } else {

            desiredRPM = manualRPMLevels[manualRPMIndex];

        }

        targetRPM = shooterEnabled ? desiredRPM : 0;

        // ======================================
        // 14. CONVERT RPM TO TICKS PER SECOND
        // ======================================

        targetTPS = rpmToTPS(targetRPM);

        // ======================================
        // 15. CONTROL SHOOTER
        // ======================================

        if (shooterEnabled && targetRPM > 0) {

            shooter.setVelocity(targetTPS);

        } else {

            shooter.setVelocity(0);

        }

        // ======================================
        // 16. MEASURE ACTUAL SHOOTER RPM
        // ======================================

        actualRPM = tpsToRPM(shooter.getVelocity());

        // ======================================
        // 17. SHOOTER READINESS
        // ======================================

        boolean positionReady =
                autoAimEnabled &&
                        positionError < POSITION_TOLERANCE;

        boolean headingReady =
                Math.abs(headingError) < HEADING_TOLERANCE;

        boolean rpmReady =
                shooterEnabled &&
                        targetRPM > 0 &&
                        Math.abs(actualRPM - targetRPM)
                                < RPM_TOLERANCE;

        boolean allConditions =
                autoAimEnabled &&
                        positionReady &&
                        headingReady &&
                        rpmReady;

        if (allConditions) {

            if (shooterReadySince == 0) {

                shooterReadySince =
                        System.currentTimeMillis();

            }

        } else {

            shooterReadySince = 0;

        }

        readyToShoot =
                shooterReadySince != 0 &&
                        System.currentTimeMillis()
                                - shooterReadySince >= READY_TIME_MS;

        // ======================================
        // 18. INTAKE CONTROL
        // ======================================

        boolean intakeButton = gamepad1.b;

        if (intakeButton && !previousIntakeButton) {

            checkingIntake = !checkingIntake;

            if (checkingIntake) {

                intake.setPower(-1.0);

            } else {

                intake.setPower(0.0);

            }

            transfer.setPower(-1.0);

        }

        previousIntakeButton = intakeButton;

        // Existing intake/transfer reverse control.

        if (gamepad1.left_trigger > 0.5) {

            intake.setPower(-1.0);
            transfer.setPower(1.0);

        }

        if (gamepad1.left_bumper) {

            intake.setPower(0.0);
            transfer.setPower(-1.0);

        }

        // ======================================
        // 19. GATED SHOOTING / TRANSFER
        // ======================================

        // Right trigger requests feeding.
        // Transfer will only run when the robot is ready.

        if (gamepad1.right_trigger > 0.5) {

            if (readyToShoot) {

                transfer.setPower(1.0);

            } else {

                transfer.setPower(0.0);

            }

        }

        // ======================================
        // 20. UPDATE TELEMETRY
        // ======================================

        telemetry.addData("STATUS", "RUNNING");

        telemetry.addData("Alliance", alliance);

        telemetry.addData("Auto Aim", autoAimEnabled);

        telemetry.addData("Robot X (in)", "%.2f", robotX);
        telemetry.addData("Robot Y (in)", "%.2f", robotY);

        telemetry.addData(
                "Robot Heading (deg)",
                "%.2f",
                Math.toDegrees(robotHeading));

        telemetry.addData("Target X", targetX);
        telemetry.addData("Target Y", targetY);
        telemetry.addData("Target Z (in)", TARGET_Z);

        telemetry.addData(
                "Hive Distance (in)",
                "%.2f",
                distance);

        telemetry.addData(
                "Desired Heading (deg)",
                "%.2f",
                Math.toDegrees(desiredHeading));

        telemetry.addData(
                "Heading Error (deg)",
                "%.2f",
                Math.toDegrees(headingError));

        telemetry.addData(
                "Position Error (in)",
                "%.2f",
                positionError);

        telemetry.addData(
                "Shooter Target RPM",
                "%.0f",
                targetRPM);

        telemetry.addData(
                "Shooter Actual RPM",
                "%.0f",
                actualRPM);

        telemetry.addData(
                "Shooter Enabled",
                shooterEnabled);

        telemetry.addData(
                "Automatic RPM Mode",
                automaticRPMMode);

        telemetry.addData(
                "RPM Table Calibrated",
                AUTO_RPM_CALIBRATED);

        telemetry.addData(
                "Manual RPM Level",
                manualRPMIndex + 1);

        telemetry.addData(
                "Position Ready",
                positionReady);

        telemetry.addData(
                "Heading Ready",
                headingReady);

        telemetry.addData(
                "RPM Ready",
                rpmReady);

        telemetry.addData(
                "READY TO SHOOT",
                readyToShoot);

        telemetry.addData(
                "Intake Power",
                intake.getPower());

        telemetry.addData(
                "Transfer Power",
                transfer.getPower());

        telemetry.update();

        lastRuntime = currentRuntime;
    }

    // ==========================================
    // MECANUM DRIVETRAIN
    // ==========================================

    private void driveRobot(
            double fieldX,
            double fieldY,
            double rotate,
            double heading) {

        // Field-centric transformation.
        // Retains the coordinate convention from
        // your original TeleOpMecanumIII.

        double drive =
                fieldX * Math.cos(heading)
                        + fieldY * Math.sin(heading);

        double strafe =
                fieldX * Math.sin(heading)
                        - fieldY * Math.cos(heading);

        double fLeftPow =
                drive + rotate + strafe;

        double bLeftPow =
                drive + rotate - strafe;

        double fRightPow =
                drive - rotate - strafe;

        double bRightPow =
                drive - rotate + strafe;

        double scale = Math.max(
                1.0,
                Math.max(
                        Math.max(
                                Math.abs(fLeftPow),
                                Math.abs(bLeftPow)),
                        Math.max(
                                Math.abs(fRightPow),
                                Math.abs(bRightPow))
                )
        );

        leftDriveF.setPower(fLeftPow / scale);
        leftDriveB.setPower(bLeftPow / scale);

        rightDriveF.setPower(fRightPow / scale);
        rightDriveB.setPower(bRightPow / scale);
    }

    // ==========================================
    // DISTANCE-BASED RPM CALCULATION
    // ==========================================

    private double calculateRPM(double distance) {

        if (!AUTO_RPM_CALIBRATED) {
            return 0;
        }

        int last = calibrationDistances.length - 1;

        if (distance <= calibrationDistances[0]) {
            return calibrationRPM[0];
        }

        if (distance >= calibrationDistances[last]) {
            return calibrationRPM[last];
        }

        for (int i = 0; i < last; i++) {

            if (distance >= calibrationDistances[i]
                    && distance <= calibrationDistances[i + 1]) {

                double ratio =
                        (distance - calibrationDistances[i])
                                /
                                (calibrationDistances[i + 1]
                                        - calibrationDistances[i]);

                return calibrationRPM[i]
                        + ratio * (
                        calibrationRPM[i + 1]
                                - calibrationRPM[i]);
            }
        }

        return 0;
    }

    // ==========================================
    // RPM CONVERSION
    // ==========================================

    private double rpmToTPS(double rpm) {

        return rpm * ticksPerRev / 60.0;
    }

    private double tpsToRPM(double tps) {

        return tps * 60.0 / ticksPerRev;
    }

    // ==========================================
    // ANGLE NORMALIZATION
    // ==========================================

    private double normalizeAngle(double angle) {

        return Math.atan2(
                Math.sin(angle),
                Math.cos(angle)
        );
    }

    // ==========================================
    // POWER LIMITING
    // ==========================================

    private double clamp(
            double value,
            double minimum,
            double maximum) {

        return Math.max(
                minimum,
                Math.min(maximum, value)
        );
    }

    // ==========================================
    // STOP
    // ==========================================

    @Override
    public void stop() {

        leftDriveF.setPower(0);
        leftDriveB.setPower(0);

        rightDriveF.setPower(0);
        rightDriveB.setPower(0);

        intake.setPower(0);
        transfer.setPower(0);

        shooter.setVelocity(0);

        autoAimEnabled = false;
        shooterEnabled = false;

        readyToShoot = false;
    }
}

