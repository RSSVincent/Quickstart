package org.firstinspires.ftc.teamcode.TeleOpMode;

// =====================================================================
// VincentAutoAimTeleOp.java
//
// Your toggle controls (A/B/X, bumpers) + a "virtual turret":
// the whole robot turns itself to face the hive whenever it is inside an
// AIM ZONE, and the shooter speed can change by REGION or DISTANCE.
//
// WHERE THINGS LIVE (so you can find them fast):
//   * The field regions (aim zones, velocity regions, distance bands)
//     are all in  VincentShootingZones.java   <-- edit the field map THERE
//   * The math (turn controller, lookup, ready timer) is in
//     VincentAimLogic.java
//   * This file ties it together. Search for the "=== SECTION" banners.
//
// This file does NOT edit any existing team file. It only READS the pose
// from Constants.create(...) (already tuned with Pedro) and uses the same
// drive motor names/directions as TeleOpMecanumIV.
// =====================================================================

// ---------- IMPORTS (Python: "import ..." / "from x import y") ----------
import com.bylazar.configurables.annotations.Configurable;   // Panels live-tuning tag
import com.pedropathing.follower.Follower;                    // Pedro: tracks where the robot is
import com.pedropathing.math.Pose;                            // Pedro: an (x, y, heading) position
import org.firstinspires.ftc.teamcode.PositStorage;           // pose saved by the autonomous
import com.qualcomm.robotcore.eventloop.opmode.OpMode;        // base class for a TeleOp program
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;        // makes it show up on the Driver Station
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;             // motor class that supports setVelocity()
import com.qualcomm.robotcore.util.ElapsedTime;               // a stopwatch (Python: time.time())

import org.firstinspires.ftc.teamcode.pedro.Constants;        // the team's Pedro setup (read-only use)

// @Configurable = "show my public static variables in Panels so I can edit them live".
@Configurable
@TeleOp(name = "Mark IX", group = "Competition")
public class VincentAutoAimTeleOp extends OpMode {

    // =================================================================
    // TUNABLE NUMBERS  (edit live in Panels: http://192.168.43.1:8001 )
    // They must be "public static" and NOT "final" so Panels can change them.
    // After typing a new value in Panels press its update / "Update All" button.
    // =================================================================

    // ----- Mechanism speeds (encoder ticks per second; max about 2800) -----
    public static double INTAKE_VELOCITY   = 2800;
    public static double TRANSFER_VELOCITY = 2800;
    // Tuned shooter PIDF (from the shooter tuner). The autos use these same numbers.
    public static double SHOOTER_P = 35;
    public static double SHOOTER_I = 0;
    public static double SHOOTER_D = 0;
    public static double SHOOTER_F = 11.73;
    public static double SHOOTER_VELOCITY  = 1450;   // manual speed (the last-resort fallback, see SECTION C)

    // =================================================================
    // === SECTION A: WHERE AUTO-AIM IS ALLOWED  (the aim zones) ========
    // =================================================================
    // The zone SHAPES are in VincentShootingZones.java (AIM_ZONES_RED / _BLUE).
    //
    // HOW AUTO-AIM DECIDES TO TURN THE ROBOT (every loop):
    //   aim is wanted  = (USE_AIM_ZONES and robot is inside an aim zone and
    //                     the master switch is on)   OR   LEFT TRIGGER is held
    //   aim is active  = aim is wanted AND the driver is NOT pushing the right stick
    //   -> the driver can always grab the turn back by moving the right stick.
    //   -> holding the LEFT TRIGGER aims ANYWHERE on the field, even outside the zones.
    //   -> D-PAD UP toggles the master switch (turn zone auto-aim off/on mid-match).
    //
    // Leave this FALSE until you have replaced the placeholder zones with
    // real coordinates in VincentShootingZones.java.
    public static boolean USE_AIM_ZONES = false;

    // ----- Where the robot starts on the field (Pedro inches / degrees) -----
    // The aim is only as good as this! Put the robot EXACTLY here at INIT.
    // (10, 10, 0) is what TeleOpMecanumIV uses.
    // START_* is only used at INIT. Later, when you have an autonomous, change START_*
    // to where the autonomous ends. The d-pad left reset does NOT use these (see RESET_* below).
    public static double START_X = 10;
    public static double START_Y = 10;
    public static double START_HEADING_DEG = 0;

    // ----- ODOMETRY RESET POINT (d-pad left) -----
    // A FIXED spot on the field you can always put the robot on and press Y to fix
    // the odometry. It is the same as the current start (10, 10, 0) and stays here even
    // if START_* changes later for an autonomous. Put the robot EXACTLY here (center of
    // the robot, facing RESET_HEADING_DEG) before pressing Y.
    public static double RESET_X = 10;
    public static double RESET_Y = 10;
    public static double RESET_HEADING_DEG = 0;

    // ----- Auto-align button: hold the LEFT TRIGGER past this much (0 to 1) -----
    public static double AIM_TRIGGER_THRESHOLD = 0.5;

    // ----- Hive PIVOT positions, Pedro inches -----
    // These are the pivot point of each hive (the old aim point).
    // COPIED from TeleOpMecanumIV / HiveCalc. Measure and fix them if aiming looks off.
    public static double RED_TARGET_X  = 60;
    public static double RED_TARGET_Y  = 72;
    public static double BLUE_TARGET_X = 84;
    public static double BLUE_TARGET_Y = 72;

    // ----- Two-sided hive: the aim point moves along the hive depending on which half
    // of the field the robot is on. -----
    // The aim point = pivot +/- HIVE_AIM_OFFSET_IN, measured along the hive.
    // USE_SPLIT_AIM false -> always aim at the pivot (the old behavior).
    public static boolean USE_SPLIT_AIM = true;
    public static double HIVE_AIM_OFFSET_IN = 18.5;    // measured: 18.5 inches from the pivot, along the hive
    // Which way the hive runs, in field degrees: 0 = along +X, 90 = along +Y.
    // ASSUMED 90 (along Y). CHANGE THIS if the hive runs the other way.
    public static double HIVE_AXIS_DEG = 90;
    // The "half of the field" line goes through the pivot, square to the hive.
    // With the axis at 90 that means: robot y above the pivot y = one half, below = the other.
    // true  -> aim at the hive end on the SAME half the robot is on
    // false -> aim at the end on the OPPOSITE half
    // ASSUMED true. If the robot aims at the wrong end, flip this in Panels.
    public static boolean AIM_END_ON_ROBOT_SIDE = true;
    // Near the dividing line the choice could flicker, so it only switches after the robot
    // is this many inches past the line (keeps the last choice in between).
    public static double SPLIT_HYSTERESIS_IN = 3;

    // If your shooter does NOT point out the front of the robot, put the angle
    // here (degrees, CCW positive). 0 = shooter points where the robot faces.
    public static double SHOOTER_HEADING_OFFSET_DEG = 0;

    // ----- Turn controller gains -----
    // AIM_KP starts from your Pedro tuning: Constants.java has
    //   c.headingFeedback.set(Controller.proportional(3.5555...))
    // so 3.56 is the P gain you already tuned for heading. AIM_KD and AIM_KS are
    // starting guesses (Pedro's tuning doesn't give an equivalent), so tune those.
    public static double AIM_KP = 2.75;    // power per radian of error. Too low = lazy, too high = wobbles
    public static double AIM_KD = .3;    // brake. Raise it if the robot overshoots / wobbles
    public static double AIM_KS = 0.05;    // minimum power to get moving. Raise if it stalls just short
    public static double AIM_MAX_POWER = 1;       // cap on turning power (0..1) for safety
    public static double AIM_DEADBAND_DEG = 1.0;    // inside this many degrees: stop turning

    // TURRET FEEL: "feedforward". When you drive past the hive, the direction to the hive
    // sweeps around. AIM_KV makes the robot turn at that sweep speed ahead of time.
    // 0 = off. Start at 0 and raise slowly (try 0.1, 0.15, 0.2) while strafing in a zone;
    // if the heading error stays near zero while you drive, it is right.
    // If it gets WORSE or twitchy, lower it.
    public static double AIM_KV = 0.0;

    // +1 or -1. Decides which way the motors turn for a given correction.
    // Default -1 follows TeleOpMecanumIV. If the robot spins AWAY from the hive, flip it to +1.
    public static double AIM_TURN_DIRECTION = -1;

    // The driver takes over turning when the right stick is pushed past this (0..1).
    public static double DRIVER_TURN_OVERRIDE = 0.15;

    // false = "dry run": runs all the aim math and shows telemetry but does NOT
    // turn the robot (you keep the right stick). Use it for the first test.
    public static boolean AIM_DRIVE_ENABLED = true;

    // ----- Driving (ALWAYS field-centric now) -----
    // Pushing the left stick "up" moves the robot toward the same part of the field no
    // matter where the robot faces. The driver stands on their alliance's side, so "up"
    // means "perpendicular to that alliance's hive":
    //   RED  driver: stick up = HIVE_AXIS_DEG - 90   (0 deg = toward +X when the hive runs along Y)
    //   BLUE driver: stick up = HIVE_AXIS_DEG + 90   (180 deg = toward -X, the opposite side)
    // Field directions in degrees: 0 = +X, 90 = +Y, 180 = -X, -90 = -Y.
    // ASSUMED from the hive axis. If "up" drives the wrong way for an alliance, add 180 to
    // its number (0 <-> 180) in Panels, or type the direction you want.
    public static double DRIVER_FORWARD_RED_DEG  = HIVE_AXIS_DEG - 90;
    public static double DRIVER_FORWARD_BLUE_DEG = HIVE_AXIS_DEG + 90;

    // Draw the robot, hive and aim line on the Panels Field view.
    // Turn it off in Panels if the drawing ever causes trouble.
    public static boolean DRAW_FIELD = true;

    // =================================================================
    // === SECTION C: SHOOTER SPEED CHOICE ==============================
    // =================================================================
    // The shooter speed is picked in this priority order (see chooseShooterVelocity() below):
    //   1) VELOCITY REGION  (an area of the field)   -- shapes in VincentShootingZones.java
    //   2) DISTANCE BAND    (a ring around the hive) -- bands in VincentShootingZones.java
    //   3) LOOKUP TABLE     (smooth blend by distance) -- table at the bottom of THIS file
    //   4) SHOOTER_VELOCITY (the manual number above)
    //
    // USE_VELOCITY_REGIONS true  -> options 1 and 2 are used. If the robot is outside every
    //                               region and band, READY is blocked (no calibrated shot there).
    //                               If USE_LOOKUP is also on, the table is used there instead.
    // USE_LOOKUP true            -> option 3 is used (when no region/band applies).
    // both false                 -> always SHOOTER_VELOCITY.
    //
    // Leave both FALSE until the numbers are measured.
    public static boolean USE_VELOCITY_REGIONS = false;
    public static boolean USE_LOOKUP = false;

    // ----- Ready-check tolerances -----
    public static double READY_HEADING_TOL_DEG = 3.0;    // must be aimed within this many degrees
    public static double READY_SHOOTER_TOL = 50;          // shooter within this many ticks/sec of target
    public static double READY_MAX_TURN_RATE_DEG = 15;    // robot must turn slower than this (deg/s)
    public static double READY_MAX_SPEED = 4;             // robot must drive slower than this (in/s)
    public static double READY_HOLD_SECONDS = 0.25;       // must stay good this long to become READY
    public static double READY_STAY_MULTIPLIER = 2.0;     // once READY, tolerances are this many times looser

    // For the RPM number on the telemetry only. 6000 rpm goBILDA Yellowjacket = 28 ticks/rev.
    public static double SHOOTER_TICKS_PER_REV = 28;

    // =================================================================
    // MOTOR DIRECTIONS - flip a "true"/"false" here if a motor spins the wrong way.
    // (private static final = a constant, like an ALL_CAPS variable in Python)
    // =================================================================
    private static final boolean INTAKE_REVERSED   = true;
    private static final boolean TRANSFER_REVERSED = false;
    private static final boolean SHOOTER_REVERSED  = false;

    // =================================================================
    // LOOKUP TABLE (SECTION C, option 3)   distance to hive in INCHES -> shooter ticks/sec
    //
    // !!! THESE ARE PLACEHOLDERS, NOT REAL DATA !!!
    // Distances must go from small to large. Add/remove rows as you like; both
    // lists need the SAME length. The table counts as "in range" only between the
    // first and last distance; outside that READY is blocked.
    // =================================================================
    private static final double[] TABLE_DISTANCE_IN = { 24,   36,   48,   60,   72 };
    private static final double[] TABLE_VELOCITY    = { 1100, 1300, 1500, 1700, 1900 };

    // =================================================================
    // THINGS THE PROGRAM REMEMBERS BETWEEN LOOPS  (like instance variables, self.x)
    // =================================================================

    // ----- Hardware -----
    private Follower follower;                // gives us the robot's position (x, y, heading)
    private DcMotor leftDriveF, leftDriveB, rightDriveF, rightDriveB;
    private DcMotorEx intakeMotor, transferMotor, shooterMotor;

    // ----- Helper objects from VincentAimLogic.java -----
    private final VincentAimLogic.TurnController turnController = new VincentAimLogic.TurnController();
    private final VincentAimLogic.ReadyChecker readyChecker = new VincentAimLogic.ReadyChecker();

    // ----- Timing -----
    private final ElapsedTime timer = new ElapsedTime();   // a stopwatch
    private double lastTime = 0;

    // ----- Toggle states -----
    private boolean intakeOn = false;
    private boolean transferOn = false;
    private boolean shooterOn = false;
    private boolean zoneAimMaster = true;  // D-PAD UP toggles this (only matters when USE_AIM_ZONES)
    private boolean lastReset = false;     // for "was Y (reset) just pressed?"
    private boolean lastAimActive = false; // for "did aiming just start?"
    private int hiveHalf = 1;                  // +1 or -1: which half of the field the robot is on (see HIVE_AXIS_DEG)

    // ----- Alliance (picked during INIT with the d-pad) -----
    private boolean isRed = true;

    // ----- For estimating how fast the robot is moving -----
    private boolean hasLastPose = false;
    private double lastX, lastY, lastHeading;
    private double speedInPerSec = 0;      // smoothed linear speed
    private double turnRateRadPerSec = 0;  // smoothed turn speed

    // ----- For the turret feedforward: how fast is the hive's direction sweeping? -----
    private boolean hasLastDesired = false;
    private double lastDesiredHeading = 0;
    private double desiredRateRadPerSec = 0;

    // =================================================================
    // INIT: runs once when you press INIT
    // =================================================================
    @Override
    public void init() {

        // --- Pedro: where is the robot? ---
        // Same call TeleOpMecanumIV uses. (This is your PID-tuned Pedro setup.)
        follower = Constants.create(hardwareMap);
        if (PositStorage.hasAutonomousPose) {
            // An autonomous just ran: continue from where it ended.
            follower.setPose(PositStorage.autonomousEndPose);
            PositStorage.hasAutonomousPose = false;   // use it once; a re-INIT starts from START_*
        } else {
            applyStartPose();                         // normal start (START_X, START_Y, START_HEADING_DEG)
        }
        // Alliance: if an autonomous ran, use its alliance. (D-pad left/right during INIT can
        // still change it.) Not cleared, so a re-INIT keeps the same alliance.
        if (PositStorage.hasAutonomousAlliance) {
            isRed = PositStorage.autonomousIsRed;
        }
        VincentPanelsDrawing.init();      // set up the Panels field view

        // --- Drive motors: same names and directions as the team's code ---
        leftDriveF  = hardwareMap.get(DcMotor.class, "left_drive_f");
        leftDriveB  = hardwareMap.get(DcMotor.class, "left_drive_b");
        rightDriveF = hardwareMap.get(DcMotor.class, "right_drive_f");
        rightDriveB = hardwareMap.get(DcMotor.class, "right_drive_b");
        leftDriveF.setDirection(DcMotor.Direction.FORWARD);
        leftDriveB.setDirection(DcMotor.Direction.FORWARD);
        rightDriveF.setDirection(DcMotor.Direction.REVERSE);
        rightDriveB.setDirection(DcMotor.Direction.REVERSE);

        // --- Mechanism motors (names must match the Robot Configuration) ---
        intakeMotor   = hardwareMap.get(DcMotorEx.class, "intake");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        shooterMotor  = hardwareMap.get(DcMotorEx.class, "shooter");

        // "cond ? a : b" is Java's one-line if/else (Python: a if cond else b).
        intakeMotor.setDirection(INTAKE_REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        transferMotor.setDirection(TRANSFER_REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        shooterMotor.setDirection(SHOOTER_REVERSED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);

        // setVelocity() needs the encoder running.
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transferMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // Apply the tuned shooter PIDF.
        shooterMotor.setVelocityPIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);

    }

    // =================================================================
    // INIT_LOOP: runs repeatedly between INIT and PLAY. We pick the alliance here.
    // =================================================================
    @Override
    public void init_loop() {
        if (gamepad1.dpad_left)  isRed = true;     // d-pad LEFT  = RED hive
        if (gamepad1.dpad_right) isRed = false;    // d-pad RIGHT = BLUE hive

        // Only line kept during INIT: shows which alliance is selected.
        telemetry.addData("Alliance (d-pad left=RED, right=BLUE)", isRed ? "RED" : "BLUE");
        telemetry.update();
    }

    // =================================================================
    // START: runs once when you press PLAY
    // =================================================================
    @Override
    public void start() {
        timer.reset();
        lastTime = timer.seconds();
        turnController.reset();
        readyChecker.reset();
    }

    // =================================================================
    // LOOP: runs over and over (~50 times a second) after PLAY
    // =================================================================
    @Override
    public void loop() {

        // ------------------------------------------------------------
        // STEP 1: how much time passed since the last loop? ("dt")
        // ------------------------------------------------------------
        double now = timer.seconds();
        double dt = now - lastTime;
        lastTime = now;
        if (dt <= 0.001) {
            dt = 0.02;        // safety: avoid dividing by ~0
        }

        // ------------------------------------------------------------
        // STEP 2: where is the robot right now?
        // (Same two lines TeleOpMecanumIV uses.)
        // ------------------------------------------------------------
        follower.localizer.update();
        Pose pose = follower.pose();
        double robotX = pose.x();                 // inches
        double robotY = pose.y();                 // inches
        double robotHeading = pose.heading();     // radians, CCW positive

        // D-pad LEFT: "I put the robot on the RESET point" -> reset the odometry pose.
        boolean resetNow = gamepad1.dpad_left;
        if (resetNow && !lastReset) {
            applyResetPose();
            hasLastPose = false;
            hasLastDesired = false;
        }
        lastReset = resetNow;

        updateMotionEstimate(robotX, robotY, robotHeading, dt);

        // ------------------------------------------------------------
        // STEP 3: geometry. Distance to the hive and which way to face.
        // ------------------------------------------------------------
        // The pivot point of this alliance's hive.
        double pivotX = isRed ? RED_TARGET_X : BLUE_TARGET_X;
        double pivotY = isRed ? RED_TARGET_Y : BLUE_TARGET_Y;

        // Start by aiming at the pivot. If USE_SPLIT_AIM is on, slide the aim point along the hive.
        double targetX = pivotX;
        double targetY = pivotY;
        if (USE_SPLIT_AIM) {
            // "axis" = a length-1 arrow pointing along the hive.
            double axisX = Math.cos(Math.toRadians(HIVE_AXIS_DEG));
            double axisY = Math.sin(Math.toRadians(HIVE_AXIS_DEG));
            // along = how far the robot is from the pivot, measured along the hive
            // (positive = toward the arrow's tip). That tells us which half we are on.
            double along = (robotX - pivotX) * axisX + (robotY - pivotY) * axisY;
            if (along > SPLIT_HYSTERESIS_IN)       hiveHalf = 1;
            else if (along < -SPLIT_HYSTERESIS_IN) hiveHalf = -1;
            // Python: end = hiveHalf if AIM_END_ON_ROBOT_SIDE else -hiveHalf
            int end = AIM_END_ON_ROBOT_SIDE ? hiveHalf : -hiveHalf;
            targetX = pivotX + end * HIVE_AIM_OFFSET_IN * axisX;
            targetY = pivotY + end * HIVE_AIM_OFFSET_IN * axisY;
        }

        double distance = VincentAimLogic.distanceTo(robotX, robotY, targetX, targetY);

        // The heading we WANT = direction to the hive, adjusted if the shooter isn't on the front.
        double desiredHeading = VincentAimLogic.headingTo(robotX, robotY, targetX, targetY)
                + Math.toRadians(SHOOTER_HEADING_OFFSET_DEG);

        // Error = how far we still have to turn (wrapped to -180..+180 degrees).
        // Positive error = hive is to our LEFT (turn counter-clockwise).
        double headingError = VincentAimLogic.normalizeAngle(desiredHeading - robotHeading);

        // How fast is the direction-to-hive sweeping around us? (for the turret feedforward)
        updateDesiredRate(desiredHeading, dt);

        // ------------------------------------------------------------
        // STEP 4: === SECTION A === DECIDE IF AUTO-AIM IS ACTIVE
        //   Zones come from VincentShootingZones.java.
        // ------------------------------------------------------------
        if (gamepad1.dpadUpWasPressed()) {
            zoneAimMaster = !zoneAimMaster;          // D-PAD UP: master switch for zone auto-aim
        }

        // Which aim zone are we in? (null = none, like Python None)
        VincentShootingZones.Zone aimZone = null;
        if (USE_AIM_ZONES) {
            aimZone = VincentShootingZones.findAimZone(isRed, robotX, robotY);
        }
        boolean inAimZone = (aimZone != null);

        boolean aimHeld = gamepad1.left_trigger > AIM_TRIGGER_THRESHOLD;     // manual aim anywhere (LEFT TRIGGER)
        boolean zoneAim = zoneAimMaster && inAimZone;                        // automatic aim in a zone
        boolean aimWanted = aimHeld || zoneAim;
        boolean driverTurning = Math.abs(gamepad1.right_stick_x) > DRIVER_TURN_OVERRIDE;
        boolean aimActive = aimWanted && !driverTurning;                     // the driver's stick always wins

        if (aimActive && !lastAimActive) {
            turnController.reset();           // fresh start each time aiming (re)starts
        }
        lastAimActive = aimActive;

        // ------------------------------------------------------------
        // STEP 5: THE TURN CONTROLLER (only does work while aim is active)
        // ------------------------------------------------------------
        double aimOutput = 0;
        if (aimActive) {
            aimOutput = turnController.update(
                    headingError, dt,
                    AIM_KP, AIM_KD, AIM_KS,
                    AIM_MAX_POWER, Math.toRadians(AIM_DEADBAND_DEG),
                    AIM_KV * desiredRateRadPerSec);      // turret feedforward
            // Feedforward is only useful while we are actually outside the deadband.
        }

        // ------------------------------------------------------------
        // STEP 6: driving
        //   left stick  = move (always field-centric, direction depends on the alliance)
        //   right stick = turn (the aim takes over turning while aim is active)
        // ------------------------------------------------------------
        double stickX = gamepad1.left_stick_x;
        double stickY = -gamepad1.left_stick_y;          // FTC stick up is negative, so flip it

        // Which field direction does "stick up" mean for this alliance's driver?
        double driverForwardDeg = isRed ? DRIVER_FORWARD_RED_DEG : DRIVER_FORWARD_BLUE_DEG;
        double[] moves = VincentAimLogic.fieldCentric(stickX, stickY, driverForwardDeg, robotHeading);
        double drive = moves[0];
        double strafe = moves[1];

        double turn;
        if (aimActive && AIM_DRIVE_ENABLED) {
            turn = AIM_TURN_DIRECTION * aimOutput;       // controller turns the robot
        } else {
            turn = gamepad1.right_stick_x;               // driver turns the robot
        }
        driveRobot(drive, strafe, turn);

        // ------------------------------------------------------------
        // STEP 7: toggles (same buttons as VincentToggleMotors)
        //   A = intake, B = transfer, X = shooter.
        // ------------------------------------------------------------
        if (gamepad1.aWasPressed()) intakeOn = !intakeOn;
        if (gamepad1.bWasPressed()) transferOn = !transferOn;
        if (gamepad1.xWasPressed()) shooterOn = !shooterOn;

        // ------------------------------------------------------------
        // STEP 8: === SECTION C === SHOOTER SPEED
        // ------------------------------------------------------------
        ShooterChoice choice = chooseShooterVelocity(robotX, robotY, distance);
        double shooterTarget = shooterOn ? choice.velocity : 0;
        double shooterActual = shooterMotor.getVelocity();

        // ------------------------------------------------------------
        // STEP 9: READY CHECK
        // ------------------------------------------------------------
        boolean strictOk = allReadyConditionsOk(1.0, aimActive, shooterTarget, shooterActual,
                headingError, choice.valid);
        boolean looseOk  = allReadyConditionsOk(READY_STAY_MULTIPLIER, aimActive, shooterTarget, shooterActual,
                headingError, choice.valid);
        boolean ready = readyChecker.update(strictOk, looseOk, dt, READY_HOLD_SECONDS);

        // ------------------------------------------------------------
        // STEP 10: decide each mechanism motor's speed.
        //   Bumpers reverse while held (they win over everything).
        //   RIGHT TRIGGER = "shoot": the transfer ONLY feeds while READY.
        // ------------------------------------------------------------
        double intakeTarget = 0;
        if (gamepad1.left_bumper) {
            intakeTarget = -INTAKE_VELOCITY;
        } else if (intakeOn) {
            intakeTarget = INTAKE_VELOCITY;
        }

        double transferTarget = 0;
        if (gamepad1.right_bumper) {
            transferTarget = -TRANSFER_VELOCITY;                    // reverse while held
        } else if (gamepad1.right_trigger > 0.5) {
            transferTarget = ready ? TRANSFER_VELOCITY : 0;         // gated feed
        } else if (transferOn) {
            transferTarget = TRANSFER_VELOCITY;                     // plain toggle (B)
        }

        intakeMotor.setVelocity(intakeTarget);
        transferMotor.setVelocity(transferTarget);
        shooterMotor.setVelocity(shooterTarget);

        // ------------------------------------------------------------
        // STEP 10b: draw on the Panels field view
        //   blue circle + line = robot and the way it faces
        //   red circle         = the hive
        //   green line         = robot to hive (aimed when it matches the blue line)
        // ------------------------------------------------------------
        if (DRAW_FIELD) {
            VincentPanelsDrawing.drawRobot(pose);
            VincentPanelsDrawing.drawTarget(targetX, targetY);
            VincentPanelsDrawing.drawAimLine(pose, targetX, targetY);
            VincentPanelsDrawing.update();
        }

        // ------------------------------------------------------------
        // STEP 12: telemetry (what you see on the Driver Station)
        // ------------------------------------------------------------
        // Only these three lines are shown: target / actual speed (ticks per second).
        telemetry.addData("Intake target / actual", "%.0f / %.0f", intakeTarget, intakeMotor.getVelocity());
        telemetry.addData("Transfer target / actual", "%.0f / %.0f", transferTarget, transferMotor.getVelocity());
        telemetry.addData("Shooter target / actual", "%.0f / %.0f", shooterTarget, shooterActual);
        telemetry.update();
    }

    // =================================================================
    // STOP: runs once when you press STOP. Make sure everything goes quiet.
    // =================================================================
    @Override
    public void stop() {
        leftDriveF.setPower(0);
        leftDriveB.setPower(0);
        rightDriveF.setPower(0);
        rightDriveB.setPower(0);
        intakeMotor.setVelocity(0);
        transferMotor.setVelocity(0);
        shooterMotor.setVelocity(0);
    }

    // =================================================================
    // === SECTION C (code): WHICH SHOOTER SPEED RIGHT NOW? =============
    // =================================================================

    /** A little bundle of 3 values (like a Python tuple / dataclass). */
    private static class ShooterChoice {
        double velocity;    // ticks per second to aim for
        String source;      // text for telemetry: where the number came from
        boolean valid;      // false = "this is not a calibrated shooting spot, don't feed"
    }

    /**
     * Pick the shooter speed. Priority (first that applies wins):
     *   1) velocity REGION   2) distance BAND   3) lookup TABLE   4) manual SHOOTER_VELOCITY
     */
    private ShooterChoice chooseShooterVelocity(double robotX, double robotY, double distance) {

        ShooterChoice c = new ShooterChoice();
        c.velocity = SHOOTER_VELOCITY;           // default: the manual number
        c.source = "manual SHOOTER_VELOCITY";
        c.valid = true;

        if (USE_VELOCITY_REGIONS) {
            // ---- 1) VELOCITY REGIONS (areas of the field; shapes in VincentShootingZones.java) ----
            VincentShootingZones.Zone region =
                    VincentShootingZones.findVelocityRegion(isRed, robotX, robotY);
            if (region != null) {
                c.velocity = region.value;
                c.source = "region: " + region.name;
                return c;
            }

            // ---- 2) DISTANCE BANDS (rings around the hive; in VincentShootingZones.java) ----
            VincentShootingZones.Band band = VincentShootingZones.findBand(distance);
            if (band != null) {
                c.velocity = band.velocity;
                c.source = "band: " + band.name;
                return c;
            }

            // Not in any region or band. Use the table if it is on, otherwise block READY.
            if (!USE_LOOKUP) {
                c.source = "outside every region and band (manual speed, feeding blocked)";
                c.valid = false;
                return c;
            }
        }

        if (USE_LOOKUP) {
            // ---- 3) LOOKUP TABLE (smooth blend by distance; table is at the top of this file) ----
            c.velocity = VincentAimLogic.lookup(distance, TABLE_DISTANCE_IN, TABLE_VELOCITY);
            c.source = "lookup table";
            c.valid = distance >= TABLE_DISTANCE_IN[0]
                    && distance <= TABLE_DISTANCE_IN[TABLE_DISTANCE_IN.length - 1];
            if (!c.valid) {
                c.source = "lookup table (distance outside table range)";
            }
        }

        // ---- 4) otherwise: manual SHOOTER_VELOCITY (already set above) ----
        return c;
    }

    // =================================================================
    // HELPER METHODS (like extra def functions in Python)
    // =================================================================

    /** Tell Pedro "the robot is at the start position right now". (Used at INIT.) */
    private void applyStartPose() {
        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
    }

    /** Tell Pedro "the robot is on the fixed RESET point right now". (Y button.) */
    private void applyResetPose() {
        follower.setPose(new Pose(RESET_X, RESET_Y, Math.toRadians(RESET_HEADING_DEG)));
    }

    /**
     * The ready test. "scale" widens every tolerance (1.0 = tight, 2.0 = twice as loose).
     * ALL of these must be true:
     *   - auto-aim is active
     *   - this is a valid shooting spot (inside a region/band/table range)
     *   - shooter is on and has a real target speed, and is close to it
     *   - we face the hive within the heading tolerance
     *   - the robot is not still turning or sliding around
     * "&&" is Python's "and".
     */
    private boolean allReadyConditionsOk(double scale, boolean aimActive,
                                         double shooterTarget, double shooterActual,
                                         double headingError, boolean validSpot) {
        return aimActive
                && validSpot
                && headingOk(scale, headingError)
                && shooterOk(scale, shooterTarget, shooterActual)
                && stillOk(scale);
    }

    /** Are we facing the hive closely enough? */
    private boolean headingOk(double scale, double headingError) {
        return Math.abs(headingError) < Math.toRadians(READY_HEADING_TOL_DEG) * scale;
    }

    /** Is the shooter on and close to its target speed? */
    private boolean shooterOk(double scale, double shooterTarget, double shooterActual) {
        return shooterTarget > 0
                && Math.abs(shooterActual - shooterTarget) < READY_SHOOTER_TOL * scale;
    }

    /** Has the robot (almost) stopped turning and sliding? */
    private boolean stillOk(double scale) {
        return Math.abs(turnRateRadPerSec) < Math.toRadians(READY_MAX_TURN_RATE_DEG) * scale
                && speedInPerSec < READY_MAX_SPEED * scale;
    }

    /**
     * Work out how fast the robot is moving by comparing this loop's pose to the last one.
     * Then smooth it a little (mix 70% old + 30% new) so one noisy reading can't fool us.
     */
    private void updateMotionEstimate(double x, double y, double heading, double dt) {
        if (hasLastPose) {
            double rawSpeed = Math.hypot(x - lastX, y - lastY) / dt;
            double rawTurn = VincentAimLogic.normalizeAngle(heading - lastHeading) / dt;
            speedInPerSec = 0.7 * speedInPerSec + 0.3 * rawSpeed;
            turnRateRadPerSec = 0.7 * turnRateRadPerSec + 0.3 * rawTurn;
        }
        lastX = x;
        lastY = y;
        lastHeading = heading;
        hasLastPose = true;
    }

    /** How fast (rad/s) is the direction to the hive changing? Smoothed like the above. */
    private void updateDesiredRate(double desiredHeading, double dt) {
        if (hasLastDesired) {
            double raw = VincentAimLogic.normalizeAngle(desiredHeading - lastDesiredHeading) / dt;
            desiredRateRadPerSec = 0.7 * desiredRateRadPerSec + 0.3 * raw;
        }
        lastDesiredHeading = desiredHeading;
        hasLastDesired = true;
    }

    /**
     * Mecanum mixing. Inputs are already robot-relative:
     *   drive  : + = forward
     *   strafe : + = right
     *   turn   : + = clockwise  (left side forward, right side backward)
     */
    private void driveRobot(double drive, double strafe, double turn) {
        double frontLeft  = drive + turn + strafe;
        double backLeft   = drive + turn - strafe;
        double frontRight = drive - turn - strafe;
        double backRight  = drive - turn + strafe;

        // If any wheel wants more than 100% power, shrink all four equally
        // so the robot still goes in the intended direction.
        double biggest = Math.max(1.0,
                Math.max(Math.max(Math.abs(frontLeft), Math.abs(backLeft)),
                        Math.max(Math.abs(frontRight), Math.abs(backRight))));

        leftDriveF.setPower(frontLeft / biggest);
        leftDriveB.setPower(backLeft / biggest);
        rightDriveF.setPower(frontRight / biggest);
        rightDriveB.setPower(backRight / biggest);
    }
}