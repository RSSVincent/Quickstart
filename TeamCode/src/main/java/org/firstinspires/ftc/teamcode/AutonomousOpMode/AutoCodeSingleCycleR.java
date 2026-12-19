package org.firstinspires.ftc.teamcode.AutonomousOpMode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow ;

import org.firstinspires.ftc.teamcode.PositStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.TeleOpMode.VincentAimLogic;
import org.firstinspires.ftc.teamcode.TeleOpMode.VincentAutoAimTeleOp;
import org.firstinspires.ftc.teamcode.TeleOpMode.VincentShootingZones;

@Autonomous(name = "Single Cycle R")
public class AutoCodeSingleCycleR extends OpMode{
    private Follower follower;
    private DcMotorEx flywheel;
    private DcMotor transfer;
    private DcMotor intake;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ----- Shooting sequence (step by step) -----
    //   1. spin the flywheel for SPINUP_MS
    //   2. run the intake + transfer for FEED_MS (flywheel keeps spinning)
    //   3. stop everything, then drive to park
    private static final long SPINUP_MS = 3500;
    private static final long FEED_MS = 3500;
    // true = the path to the shoot spot ends already FACING the hive (the "snap").
    private static final boolean SNAP_TO_HIVE = true;
    // Timestamps (ms) for the waits below.
    private long shootStart = 0;
    private long feedStart = 0;

    /**
     * Where to aim, using the SAME aim point as VincentAutoAimTeleOp (RED hive):
     * the hive pivot, moved along the hive depending on which half of the field we are on.
     * Returns {x, y}.
     */
    private double[] aimPoint(double robotX, double robotY) {
        double pivotX = VincentAutoAimTeleOp.RED_TARGET_X;
        double pivotY = VincentAutoAimTeleOp.RED_TARGET_Y;
        if (!VincentAutoAimTeleOp.USE_SPLIT_AIM) {
            return new double[]{pivotX, pivotY};
        }
        double axisX = Math.cos(Math.toRadians(VincentAutoAimTeleOp.HIVE_AXIS_DEG));
        double axisY = Math.sin(Math.toRadians(VincentAutoAimTeleOp.HIVE_AXIS_DEG));
        double along = (robotX - pivotX) * axisX + (robotY - pivotY) * axisY;
        int half = along >= 0 ? 1 : -1;      // (the TeleOp also keeps a small dead zone here)
        int end = VincentAutoAimTeleOp.AIM_END_ON_ROBOT_SIDE ? half : -half;
        return new double[]{
                pivotX + end * VincentAutoAimTeleOp.HIVE_AIM_OFFSET_IN * axisX,
                pivotY + end * VincentAutoAimTeleOp.HIVE_AIM_OFFSET_IN * axisY};
    }

    /**
     * Shooter speed (ticks/sec), picked the same way as the TeleOp (chooseShooterVelocity):
     *   1) velocity REGION  2) distance BAND  3) manual SHOOTER_VELOCITY
     * The TeleOp's lookup TABLE is private there, so it is not used here yet.
     */
    private double chooseShooterVelocity(double robotX, double robotY, double distance) {
        if (VincentAutoAimTeleOp.USE_VELOCITY_REGIONS) {
            VincentShootingZones.Zone region =
                    VincentShootingZones.findVelocityRegion(true, robotX, robotY);   // true = RED
            if (region != null) return region.value;

            VincentShootingZones.Band band = VincentShootingZones.findBand(distance);
            if (band != null) return band.velocity;
        }
        return VincentAutoAimTeleOp.SHOOTER_VELOCITY;   // manual speed
    }

    /**
     * Shoots one ball from wherever the robot is right now (RED alliance):
     *   1. find the aim point and the distance to it (same as the TeleOp auto-aim)
     *   2. pick the shooter speed the same way the TeleOp does
     *   3. spin the flywheel (SPINUP_MS), run intake + transfer (FEED_MS), then stop everything
     */
    public Command shoot1(){
        return sequential(
                // STEP 1: pick the speed (same as the TeleOp) and spin the flywheel up.
                instant(() -> {
                    shootStart = System.currentTimeMillis();

                    Pose pose = follower.pose();
                    double[] aim = aimPoint(pose.x(), pose.y());
                    double distance = VincentAimLogic.distanceTo(pose.x(), pose.y(), aim[0], aim[1]);

                    flywheel.setVelocity(chooseShooterVelocity(pose.x(), pose.y(), distance));
                }),
                waitUntil(() -> System.currentTimeMillis() >= shootStart + SPINUP_MS),

                // STEP 2: run the intake and transfer (flywheel keeps spinning).
                instant(() -> {
                    feedStart = System.currentTimeMillis();
                    intake.setPower(1);
                    transfer.setPower(1);
                }),
                waitUntil(() -> System.currentTimeMillis() >= feedStart + FEED_MS),

                // STEP 3: stop everything. The next command in autoBot() drives to park.
                instant(() -> {
                    intake.setPower(0);
                    transfer.setPower(0);
                    flywheel.setPower(0);
                })
        );
    }

    /**
     * The shoot pose (same x, y as the path) but with the heading turned to face the aim
     * point, using the same aim math as the TeleOp. The path to the shoot spot then ends
     * already facing the hive.
     */
    private Pose snappedShootPose() {
        Pose shoot = PathSingleCycleR.shootPose;
        Pose start = PathSingleCycleR.start;
        double[] aim = aimPoint(shoot.x(), shoot.y());
        double aimHeading = VincentAimLogic.headingTo(shoot.x(), shoot.y(), aim[0], aim[1])
                + Math.toRadians(VincentAutoAimTeleOp.SHOOTER_HEADING_OFFSET_DEG);
        // Express the heading close to the start heading so the robot takes the short way round.
        double h = start.heading() + VincentAimLogic.normalizeAngle(aimHeading - start.heading());
        return new Pose(shoot.x(), shoot.y(), h);
    }

    private Command autoBot(){
        Pose shoot = SNAP_TO_HIVE ? snappedShootPose() : PathSingleCycleR.shootPose;
        return sequential(
                follow(follower, PathSingleCycleR.startPose(shoot)),
                shoot1(),
                follow(follower, PathSingleCycleR.parkPose(shoot))
                );
    }

    @Override
    public void init() {
        Scheduler.reset();                       // clear anything left over from a previous run
        follower = Constants.create(hardwareMap);
        follower.setPose(PathSingleCycleR.start);   // tell Pedro where the robot starts
        follower.update();

        // Names must match the Robot Configuration.
        flywheel = hardwareMap.get(DcMotorEx.class, "shooter");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        intake   = hardwareMap.get(DcMotor.class, "intake");
        // Same directions as the TeleOp (its INTAKE_REVERSED = true, TRANSFER_REVERSED = false).
        intake.setDirection(DcMotor.Direction.REVERSE);
        transfer.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);   // needed for setVelocity()
        // Apply the tuned shooter PIDF (numbers live in VincentAutoAimTeleOp).
        flywheel.setVelocityPIDFCoefficients(VincentAutoAimTeleOp.SHOOTER_P, VincentAutoAimTeleOp.SHOOTER_I,
                VincentAutoAimTeleOp.SHOOTER_D, VincentAutoAimTeleOp.SHOOTER_F);
    }

    @Override
    public void start() {
        schedule(autoBot());                     // start the sequence when PLAY is pressed
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Current Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        // Save where odometry thinks the robot is, so TeleOp can continue from here.
        Pose end = follower.pose();
        PositStorage.autonomousEndPose = new Pose(end.x(), end.y(), end.heading());
        PositStorage.hasAutonomousPose = true;
        PositStorage.autonomousIsRed = true;   // this auto is for the RED alliance
        PositStorage.hasAutonomousAlliance = true;

        intake.setPower(0);
        transfer.setPower(0);
        flywheel.setPower(0);
        Scheduler.reset();
    }
}
