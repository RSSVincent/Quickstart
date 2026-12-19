package org.firstinspires.ftc.teamcode;


//Make sure this matches your file location
import com.pedropathing.math.Pose;
public class PositStorage {
    public static Pose autonomousEndPose = new Pose(0, 0, 0);
    // default pose to avoid null errors
    // Set to true by an autonomous when it saves its end pose. A TeleOp that uses the
    // pose should set it back to false after reading it.
    public static boolean hasAutonomousPose = false;

    // Which alliance the autonomous that just ran was for. The TeleOp uses it to pick RED/BLUE.
    // hasAutonomousAlliance is true once an autonomous has saved it.
    public static boolean autonomousIsRed = true;
    public static boolean hasAutonomousAlliance = false;
}