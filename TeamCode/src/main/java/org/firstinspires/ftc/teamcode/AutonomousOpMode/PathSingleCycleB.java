package org.firstinspires.ftc.teamcode.AutonomousOpMode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PathSingleCycleB {

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    public static final Pose start = poseFactory.of(82.75, 135, 270);   // y = 135 (144 - 9): robot is 18 long, center stays 9 in off the wall
    public static final Pose startBlue = poseFactory.of(82.75, 127.75, 270);   // this is the SHOOT pose
    private static final Pose endBlueStart = poseFactory.of(82.75, 127.75, 270);
    public static final Pose endBlue = poseFactory.of(130.75, 22.75, 0);
    private static final Pose endBlueControl1 = poseFactory.of(133.75, 85.75, 0);
    private static final Pose endBlueControl2 = poseFactory.of(103.75, 22.75, 0);

    public static Path startBlue() {
        return startBlue(startBlue);
    }

    // Same path, but ending at a shoot pose you give it (the auto uses this to end the
    // path already facing the hive: the "snap").
    public static Path startBlue(Pose shoot) {
        return Paths.line(start, shoot).linear(start, shoot);
    }

    public static Path endBlue() {
        return endBlue(endBlueStart);
    }

    // Park path that starts from the shoot pose you give it.
    public static Path endBlue(Pose from) {
        return Paths.curve(from, endBlueControl1, endBlueControl2, endBlue).linear(from, endBlue);
    }
}

