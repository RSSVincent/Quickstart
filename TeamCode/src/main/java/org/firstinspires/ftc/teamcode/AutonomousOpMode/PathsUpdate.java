package org.firstinspires.ftc.teamcode.AutonomousOpMode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PathsUpdate {
    private static final PoseFactory poseFactory = PoseFactory.degrees();
    public static final Pose startBlue = poseFactory.of(106.75, 141.5, 270);

    public static final Pose endBlue = poseFactory.of(130.75, 46.75, 0);

    public static final Pose startRed = poseFactory.of(36, 10, 90);
    public static final Pose endRed = poseFactory.of(10.75, 94.75, 180);

    public static Path parkBlue(){
        return line(startBlue, endBlue).linear(startBlue, endBlue);
    }
    public static Path parkRed(){
        return line(startRed, endRed).linear(startRed, endRed);
    }
}
