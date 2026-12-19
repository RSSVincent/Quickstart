package org.firstinspires.ftc.teamcode.AutonomousOpMode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow ;

import org.firstinspires.ftc.teamcode.PositStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Park Strat Red")

public class AutoCodeStrat3R extends OpMode {

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private Command sequence(){
        return sequential(follow(follower, PathsUpdate.parkRed()));
    }
    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(PathsUpdate.startRed);
        follower.update();
    }
    public void start() { schedule(sequence());}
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
        Scheduler.reset();
    }
}
