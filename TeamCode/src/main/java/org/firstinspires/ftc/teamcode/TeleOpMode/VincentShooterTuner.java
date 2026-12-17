package org.firstinspires.ftc.teamcode.TeleOpMode;

// =====================================================================
// VincentShooterTuner.java   -- a SEPARATE test OpMode, only for tuning the shooter.
//
// It does NOT touch VincentAutoAimTeleOp or any drivetrain / Pedro file.
// It runs the intake, transfer and shooter (NOT the drive motors), with the same
// controls as "Vincent Toggle Motors", so you can tune the shooter while balls
// are really being fed through, like in a match.
//
// HOW TO USE (details in the chat):
//   1. Open Panels (http://192.168.43.1:8001), find "VincentShooterTuner".
//   2. Run "Vincent Shooter Tuner" on the Driver Station.
//   3. Controls (same as Vincent Toggle Motors):
//        A = intake on/off        LEFT BUMPER (hold)  = intake backwards
//        B = transfer on/off      RIGHT BUMPER (hold) = transfer backwards
//        X = shooter on/off
//        D-pad up/down = shooter target +/- TARGET_STEP
//        Y = recovery test (shooter drops to LOW_TARGET, then back)
//   4. Edit F, P, I, D (and TARGET) in Panels, press update, watch target vs actual.
//   5. When it feels good, copy the numbers into VincentAutoAimTeleOp (see chat).
// =====================================================================

import com.bylazar.configurables.annotations.Configurable;   // Panels live-tuning tag
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;  // simple "run top to bottom" OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;        // shows up on the Driver Station
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;             // motor class with setVelocity()
import com.qualcomm.robotcore.hardware.PIDFCoefficients;      // holds the 4 numbers P, I, D, F
import com.qualcomm.robotcore.util.ElapsedTime;               // stopwatch (Python: time.time())

@Configurable
@TeleOp(name = "Vincent Shooter Tuner", group = "Tuning")
public class VincentShooterTuner extends LinearOpMode {

    // ---------- Tunable numbers (public static, NOT final, so Panels can edit them) ----------

    // Must match VincentAutoAimTeleOp. true = motor spins the other way.
    public static boolean SHOOTER_REVERSED = false;

    // Intake / transfer settings. Keep these the SAME as VincentAutoAimTeleOp
    // so the test matches the real robot.
    public static double INTAKE_VELOCITY   = 2800;
    public static double TRANSFER_VELOCITY = 2800;
    public static boolean INTAKE_REVERSED   = true;    // same as VincentAutoAimTeleOp
    public static boolean TRANSFER_REVERSED = false;

    // Speed to hold, in encoder ticks per second. Max is about 2800.
    public static double TARGET = 1500;

    // How much one d-pad press changes TARGET.
    public static double TARGET_STEP = 100;

    // The four PIDF numbers for the motor's built-in velocity controller.
    //   F (feedforward): the "guess". Power that SHOULD hold the speed with no error.
    //       Starting guess: 32767 / max ticks per sec.  32767 / 2800 = 11.7
    //   P (proportional): extra push proportional to how far below target we are.
    //   I (integral): slowly removes a leftover steady error. Keep 0 until F and P are good.
    //   D (derivative): damps overshoot/oscillation. Usually 0 for a flywheel.
    public static double F = 11.73;
    public static double P = 55;
    public static double I = 0.5;
    public static double D = 0;

    // "Recovery test": press Y and the shooter is told to drop to LOW_TARGET for
    // a moment, then jump back to TARGET. This shows how fast it recovers.
    public static double LOW_TARGET = 800;
    public static double STEP_HOLD_SEC = 1.5;   // how long to stay at LOW_TARGET

    // The speed counts as "good" when within this many ticks/sec of the target.
    public static double GOOD_TOL = 30;

    @Override
    public void runOpMode() {
        DcMotorEx intake   = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        DcMotorEx shooter  = hardwareMap.get(DcMotorEx.class, "shooter");
        intake.setDirection(INTAKE_REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        transfer.setDirection(TRANSFER_REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(SHOOTER_REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);

        // Float (coast) when off, like a real flywheel. setVelocity() needs the encoder running.
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        boolean on = false;                     // shooter toggle
        boolean intakeOn = false, transferOn = false;
        boolean stepTest = false;               // true while the B recovery test is running
        ElapsedTime stepTimer = new ElapsedTime();
        ElapsedTime settleTimer = new ElapsedTime();   // time since the target last changed
        double lastCommanded = 0;
        double peakAfterChange = 0;             // highest speed seen since target changed (overshoot)
        double timeToGood = -1;                 // seconds until we first got within GOOD_TOL

        // gamepad "was pressed" helpers (so holding a button counts once)
        boolean prevA = false, prevB = false, prevX = false, prevY = false,
                prevUp = false, prevDown = false;

        telemetry.addLine("Ready. A intake, B transfer, X shooter, bumpers = reverse, D-pad = target, Y = recovery test");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {

            // ----- Buttons -----
            boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            if (a && !prevA) intakeOn = !intakeOn;       // A: intake toggle
            if (b && !prevB) transferOn = !transferOn;   // B: transfer toggle
            if (x && !prevX) on = !on;                   // X: shooter toggle
            if (up && !prevUp) TARGET += TARGET_STEP;
            if (down && !prevDown) TARGET -= TARGET_STEP;
            if (y && !prevY && on) { stepTest = true; stepTimer.reset(); }   // Y: recovery test
            prevA = a; prevB = b; prevX = x; prevY = y; prevUp = up; prevDown = down;
            TARGET = Math.max(0, Math.min(2800, TARGET));

            // ----- Apply the PIDF numbers every loop (so Panels edits take effect live) -----
            // new PIDFCoefficients(p, i, d, f) is like a tuple of 4 numbers.
            shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(P, I, D, F));

            // ----- Decide the speed to command -----
            double commanded = 0;
            if (on) {
                commanded = TARGET;
                if (stepTest) {
                    if (stepTimer.seconds() < STEP_HOLD_SEC) commanded = LOW_TARGET;
                    else stepTest = false;      // time is up: go back to TARGET
                }
            }
            shooter.setVelocity(commanded);

            // Intake / transfer: a held bumper reverses (wins over the toggle), like Vincent Toggle Motors.
            double intakeTarget = 0, transferTarget = 0;
            if (gamepad1.left_bumper) intakeTarget = -INTAKE_VELOCITY;
            else if (intakeOn) intakeTarget = INTAKE_VELOCITY;
            if (gamepad1.right_bumper) transferTarget = -TRANSFER_VELOCITY;
            else if (transferOn) transferTarget = TRANSFER_VELOCITY;
            intake.setVelocity(intakeTarget);
            transfer.setVelocity(transferTarget);

            double actual = shooter.getVelocity();

            // ----- Bookkeeping to measure overshoot and settle time after each target change -----
            if (commanded != lastCommanded) {
                settleTimer.reset();
                peakAfterChange = actual;
                timeToGood = -1;
                lastCommanded = commanded;
            }
            peakAfterChange = Math.max(peakAfterChange, actual);
            if (timeToGood < 0 && commanded > 0 && Math.abs(actual - commanded) <= GOOD_TOL) {
                timeToGood = settleTimer.seconds();
            }
            double overshoot = Math.max(0, peakAfterChange - commanded);

            // ----- Telemetry (numbers show up in Panels; target + actual can be graphed) -----
            telemetry.addData("Intake target / actual", "%.0f / %.0f", intakeTarget, intake.getVelocity());
            telemetry.addData("Transfer target / actual", "%.0f / %.0f", transferTarget, transfer.getVelocity());
            telemetry.addData("Shooter ON", on);
            telemetry.addData("target", commanded);
            telemetry.addData("actual", actual);
            telemetry.addData("error", commanded - actual);
            telemetry.addData("overshoot (ticks/s)", overshoot);
            telemetry.addData("time to get within tol (s)", timeToGood < 0 ? "not yet" : String.format("%.2f", timeToGood));
            telemetry.addData("current (A)", shooter.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS));
            telemetry.addData("P I D F", "%.2f  %.2f  %.2f  %.2f", P, I, D, F);
            telemetry.update();
        }

        shooter.setVelocity(0);
        intake.setVelocity(0);
        transfer.setVelocity(0);
    }
}