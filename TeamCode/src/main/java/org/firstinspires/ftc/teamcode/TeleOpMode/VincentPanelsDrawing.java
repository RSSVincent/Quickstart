package org.firstinspires.ftc.teamcode.TeleOpMode;

// =====================================================================
// VincentPanelsDrawing.java  --  draws things on the Panels FIELD view.
//
// HOW IT WORKS (Python-style picture):
//   Panels has a "pen" on a picture of the field, like Python's turtle.
//     moveCursor(x, y)  -> lift the pen and put it at (x, y)
//     circle(r)         -> draw a circle of radius r at the pen
//     line(x, y)        -> draw a line from the pen to (x, y)
//     update()          -> send the finished drawing to the web page
//
// WHAT WE DRAW:
//   drawRobot(pose)               blue circle for the robot + a line for the way it faces
//   drawTarget(x, y)              red circle on the hive
//   drawAimLine(pose, tx, ty)     green line from the robot to the hive
//                                 (when the robot is perfectly aimed, the blue
//                                  heading line and this green line point the same way)
//
// COORDINATES: Pedro inches, the same numbers the Pinpoint pose gives you.
// The "offsets" line in init() tells Panels to treat (0,0) as Pedro does.
//
// USE IT FROM AN OpMode:
//   in init():   VincentPanelsDrawing.init();
//   in loop():   VincentPanelsDrawing.drawRobot(pose);
//                VincentPanelsDrawing.drawTarget(targetX, targetY);      (optional)
//                VincentPanelsDrawing.drawAimLine(pose, targetX, targetY); (optional)
//                VincentPanelsDrawing.update();
// =====================================================================

// These come from Panels. If any line is red in Android Studio, search your
// project for "PanelsField" (Ctrl+Shift+F) and copy the imports your team's
// Pedro Drawing code already uses.
import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;

import com.pedropathing.math.Pose;

public class VincentPanelsDrawing {

    // Half the robot's width in inches. Set this to your real robot (an 18-inch-wide
    // robot is about 9). It only changes how big the circle looks on screen.
    public static final double ROBOT_RADIUS = 9;

    // Size of the hive marker in inches (only changes how big it looks).
    public static final double TARGET_RADIUS = 4;

    // The "pen" for the field view. Like a Python object we create once and reuse.
    private static final FieldManager panelsField = PanelsField.INSTANCE.getField();

    // Style(fill color, outline color, outline width). Colors are web hex codes.
    // An empty fill ("") means "don't fill the shape".
    private static final Style robotStyle   = new Style("", "#3F51B5", 0.75);   // blue
    private static final Style targetStyle  = new Style("", "#E53935", 0.75);   // red
    private static final Style aimLineStyle = new Style("", "#4CAF50", 0.75);   // green

    /** Call ONCE in init(): match Panels' field to Pedro's coordinate system. */
    public static void init() {
        panelsField.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
    }

    /** Draw the robot: a circle at its position plus a line pointing the way it faces. */
    public static void drawRobot(Pose pose) {
        if (!isUsable(pose)) {
            return;                                   // nothing to draw yet
        }

        double x = pose.x();                          // inches
        double y = pose.y();                          // inches
        double heading = pose.heading();              // radians, CCW positive

        panelsField.setStyle(robotStyle);

        // Body: a circle centered on the robot.
        panelsField.moveCursor(x, y);
        panelsField.circle(ROBOT_RADIUS);

        // Heading: a line from the center out to the edge of the circle, in the
        // direction the robot faces (cos/sin turn an angle into an x/y step).
        double tipX = x + ROBOT_RADIUS * Math.cos(heading);
        double tipY = y + ROBOT_RADIUS * Math.sin(heading);
        panelsField.moveCursor(x, y);
        panelsField.line(tipX, tipY);
    }

    /** Draw a marker (a small circle) at the hive position. */
    public static void drawTarget(double x, double y) {
        if (Double.isNaN(x) || Double.isNaN(y)) {
            return;
        }
        panelsField.setStyle(targetStyle);
        panelsField.moveCursor(x, y);
        panelsField.circle(TARGET_RADIUS);
    }

    /** Draw a line from the robot's center to the hive. */
    public static void drawAimLine(Pose pose, double targetX, double targetY) {
        if (!isUsable(pose) || Double.isNaN(targetX) || Double.isNaN(targetY)) {
            return;
        }
        panelsField.setStyle(aimLineStyle);
        panelsField.moveCursor(pose.x(), pose.y());
        panelsField.line(targetX, targetY);
    }

    /** Call ONCE per loop AFTER drawing: sends the picture to the Panels page. */
    public static void update() {
        panelsField.update();
    }

    /** Is this pose safe to draw? (not missing, and no NaN "not a number" values) */
    private static boolean isUsable(Pose pose) {
        return pose != null
                && !Double.isNaN(pose.x())
                && !Double.isNaN(pose.y())
                && !Double.isNaN(pose.heading());
    }
}
