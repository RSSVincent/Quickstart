package org.firstinspires.ftc.teamcode.AutonomousOpMode;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import static com.pedropathing.ivy.Scheduler.schedule;

import org.firstinspires.ftc.teamcode.PositStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous
public class AutoCodeStrat2 extends OpMode {
    private Follower follower;
    private DcMotor flywheel;
    /**
     * This poseFactory object specifies that our poses will use degrees instead of radians.
     */
    private final PoseFactory poseFactory = PoseFactory.degrees();


    /**
     * Construct the following method to return a command for our autonomous routine. Commands string together path following with other arbitrary code you'd want executed in the middle of your
     * paths. In this case, we want to drive to our score pose, set the flywheel power to 1, wait 500ms, turn the flywheel off (power 0), then drive to our
     * park position.
     * <p>
     * See Ivy's Utility Commands: https://pedropathing.com/docs/ivy/utilities-and-decorators
     */
    private Command autoShot() {
        return sequential(
                follow(follower, Paths.path1()),
                instant(() -> flywheel.setPower(1)),
                waitUntil(() -> flywheel.getCurrentPosition() > 1000),
                instant(() -> flywheel.setPower(0)),
                follow(follower, Paths.path5())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        /**
         * Instantiate the flywheel object with configuration name "flywheel"
         */
        flywheel = hardwareMap.get(DcMotor.class, "flywheel");
        follower.setPose(Paths.start);
        follower.update();
    }

    @Override
    public void start() {
        /**
         * Use the "schedule()" method to prepare our autonomous command.
         */
        schedule();
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }


    @Override
    public void stop() {
        PositStorage.autonomousEndPose = follower.pose(); //saves your position in that file
        PositStorage.autonomousIsRed = true;   // this auto is for the RED alliance
        PositStorage.hasAutonomousAlliance = true;
        // (ASSUMED RED: this auto starts on the low-x side like the red autos. Change to false if it is for BLUE.)

    }
}



