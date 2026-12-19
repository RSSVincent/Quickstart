package org.firstinspires.ftc.teamcode.AutonomousOpMode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PathSingleCycleR {

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    public static final Pose start = poseFactory.of(58.75, 13.75, 90);
    public static final Pose shootPose = poseFactory.of(58.75, 22.75, 90);
    private static final Pose parkPoseStart = poseFactory.of(58.75, 22.75, 90);
    public static final Pose parkPose = poseFactory.of(9, 97.75, 180);   // x = 9: robot is 18 wide, so center stays 9 in off the wall
    public static final Pose parkPoseControl1 = poseFactory.of(22.75, 46.75, 0);

    public static Path startPose() {
        return startPose(shootPose);
    }

    // Same path, but ending at a shoot pose you give it (the auto uses this to end the
    // path already facing the hive: the "snap").
    public static Path startPose(Pose shoot) {
        return Paths.line(start, shoot).linear(start, shoot);
    }

    public static Path parkPose() {
        return parkPose(parkPoseStart);
    }

    // Park path that starts from the shoot pose you give it.
    public static Path parkPose(Pose from) {
        return Paths.curve(from, parkPoseControl1, parkPose).linear(from, parkPose);
    }
}

