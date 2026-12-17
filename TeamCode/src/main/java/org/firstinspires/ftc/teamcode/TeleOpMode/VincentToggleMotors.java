package org.firstinspires.ftc.teamcode.TeleOpMode;

// ---------- IMPORTS ----------
// Like "import" in Python: these pull in the FTC classes we use below.
         // lets FTC Dashboard edit our variables live
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;      // the base "program" class for TeleOp
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;      // tag that makes the program show up on the Driver Station
import com.qualcomm.robotcore.hardware.DcMotor;             // used for the RunMode setting
import com.qualcomm.robotcore.hardware.DcMotorEx;           // motor class that supports setVelocity()

// @Config tells FTC Dashboard to show this class's "public static" variables
// so you can change them from a laptop browser WITHOUT re-pushing code.
@Configurable
// @TeleOp puts this program in the Driver Station's TeleOp dropdown with this name.
@TeleOp(name = "Vincent Toggle Motors", group = "Competition")
// "extends OpMode" means: this class is an FTC program. (Similar to class MyClass(OpMode) in Python.)
public class VincentToggleMotors extends OpMode {

    // ---------- TUNABLE VELOCITIES (edit these live in FTC Dashboard) ----------
    // Units are encoder "ticks per second", NOT rpm.
    // Rough max for all your motors is about 2800 ticks/sec.
    //   1620 rpm Yellowjacket: 103.8 ticks per rev  ->  1620 / 60 * 103.8 = ~2800
    //   6000 rpm Yellowjacket:  28 ticks per rev    ->  6000 / 60 * 28    = ~2800
    // These MUST be "public static" and NOT "final" or Dashboard can't change them.
    // "double" is Java's float (a decimal number).
    public static double INTAKE_VELOCITY = 1300;
    public static double TRANSFER_VELOCITY = 1300;
    public static double SHOOTER_VELOCITY = 1500;

    // ---------- MOTOR OBJECTS ----------
    // Java needs you to declare a variable's type before using it.
    // These are empty for now; init() below connects them to the real motors.
    private DcMotorEx intakeMotor;
    private DcMotorEx transferMotor;
    private DcMotorEx shooterMotor;

    // ---------- TOGGLE STATE ----------
    // "boolean" is Java's bool (true / false).
    // These remember whether each motor is currently toggled ON.
    private boolean intakeOn = false;
    private boolean transferOn = false;
    private boolean shooterOn = false;

    // These remember whether each button was pressed during the PREVIOUS loop.
    // We need them so one press only toggles once, instead of flipping
    // on and off every loop while you hold the button down.
    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastX = false;

    // ---------- INIT: runs once when you press INIT on the Driver Station ----------
    @Override
    public void init() {
        // Look up each motor by the name in your Robot Configuration on the Driver Station.
        // CHANGE these three strings if your config names are different!
        intakeMotor   = hardwareMap.get(DcMotorEx.class, "intake");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        shooterMotor  = hardwareMap.get(DcMotorEx.class, "shooter");

        // If a motor spins the wrong way, uncomment its line below.
        // (Reverse flips what "positive velocity" means for that motor.)
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        //transferMotor.setDirection(DcMotor.Direction.REVERSE);
        //shooterMotor.setDirection(DcMotor.Direction.REVERSE);

        // setVelocity() only works if the motor uses its encoder to measure speed.
        // RUN_USING_ENCODER turns on the built-in speed control (PID).
        // Make sure each motor's encoder cable is plugged into its motor port.
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transferMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Tell the driver station we're ready.
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    // ---------- LOOP: runs over and over (~50+ times a second) after you press PLAY ----------
    @Override
    public void loop() {

        // ----- 1. READ THE BUTTONS (gamepad1 = the first controller) -----
        // Logitech F310 in "X" mode: A, B, X work like an Xbox controller.
        boolean aNow = gamepad1.a;   // intake toggle
        boolean bNow = gamepad1.b;   // transfer toggle
        boolean xNow = gamepad1.x;   // shooter toggle

        // ----- 2. TOGGLE ON A NEW PRESS -----
        // "A new press" means: pressed now AND was NOT pressed last loop.
        // "&&" means "and", "!" means "not". Same as Python's "and" / "not".
        if (aNow && !lastA) {
            intakeOn = !intakeOn;      // flip true <-> false
        }
        if (bNow && !lastB) {
            transferOn = !transferOn;
        }
        if (xNow && !lastX) {
            shooterOn = !shooterOn;
        }

        // Save the current button states so the next loop can compare against them.
        lastA = aNow;
        lastB = bNow;
        lastX = xNow;

        // ----- 3. DECIDE THE TARGET VELOCITY FOR EACH MOTOR -----
        // Start at 0 (stopped), then change it based on the buttons.
        double intakeTarget = 0;
        double transferTarget = 0;
        double shooterTarget = 0;

        // INTAKE: holding left bumper reverses it (this wins over the toggle).
        // When you let go, it goes back to whatever the toggle says.
        if (gamepad1.left_bumper) {
            intakeTarget = -INTAKE_VELOCITY;        // negative = backwards
        } else if (intakeOn) {
            intakeTarget = INTAKE_VELOCITY;
        }

        // TRANSFER: holding right bumper reverses it.
        if (gamepad1.right_bumper) {
            transferTarget = -TRANSFER_VELOCITY;
        } else if (transferOn) {
            transferTarget = TRANSFER_VELOCITY;
        }

        // SHOOTER: toggle only (no reverse, as you asked).
        if (shooterOn) {
            shooterTarget = SHOOTER_VELOCITY;
        }

        // ----- 4. SEND THE TARGETS TO THE MOTORS -----
        // setVelocity takes ticks per second.
        // We call it every loop so changes made in Dashboard take effect right away.
        intakeMotor.setVelocity(intakeTarget);
        transferMotor.setVelocity(transferTarget);
        shooterMotor.setVelocity(shooterTarget);

        // ----- 5. SHOW INFO ON THE DRIVER STATION -----
        // "Target" is what we asked for; "Actual" is what the encoder measures.
        telemetry.addData("Intake target / actual", "%.0f / %.0f", intakeTarget, intakeMotor.getVelocity());
        telemetry.addData("Transfer target / actual", "%.0f / %.0f", transferTarget, transferMotor.getVelocity());
        telemetry.addData("Shooter target / actual", "%.0f / %.0f", shooterTarget, shooterMotor.getVelocity());
        telemetry.update();
    }

    // ---------- STOP: runs once when you press STOP ----------
    @Override
    public void stop() {
        // Make sure every motor is stopped when the program ends.
        intakeMotor.setVelocity(0);
        transferMotor.setVelocity(0);
        shooterMotor.setVelocity(0);
    }
}