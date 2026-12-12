
package org.firstinspires.ftc.teamcode;

public class HiveCalc {


    public static final double RED_X = 58.0;
    public static final double RED_Y = 72.0;

    public static final double BLUE_X = 84.0;
    public static final double BLUE_Y = 72.0;

    public static final double TARGET_Z = 64.0;


    public static final double TICKS_PER_REV = 103.8;

    public enum Alliance {
        RED, BLUE
    }

    public static class ShotData {
        public double distance;
        public double targetRPM;
        public double heading;
        public double actualRPM;
        public double headingError;

        public boolean calibrated;
        public boolean readyToShoot;
    }

    public static double getDistance(
            double robotX,
            double robotY,
            Alliance alliance) {

        double targetX =
                alliance == Alliance.RED ? RED_X : BLUE_X;

        double targetY =
                alliance == Alliance.RED ? RED_Y : BLUE_Y;

        double dx = targetX - robotX;
        double dy = targetY - robotY;

        return Math.hypot(dx, dy);
    }

    public static double getTargetHeading(
            double robotX,
            double robotY,
            Alliance alliance) {

        double targetX =
                alliance == Alliance.RED ? RED_X : BLUE_X;

        double targetY =
                alliance == Alliance.RED ? RED_Y : BLUE_Y;

        return Math.atan2(
                targetY - robotY,
                targetX - robotX
        );
    }

    public static double normalizeAngle(double angle) {

        while (angle > Math.PI) {
            angle -= 2 * Math.PI;
        }

        while (angle < -Math.PI) {
            angle += 2 * Math.PI;
        }

        return angle;
    }

    public static double rpmToTPS(double rpm) {
        return rpm * TICKS_PER_REV / 60.0;
    }

    public static double tpsToRPM(double tps) {
        return tps * 60.0 / TICKS_PER_REV;
    }

    /*
     * CALIBRATION TABLE
     *
     * Replace these values with experimentally measured
     * successful shots. Automatic shooting is disabled
     * until the table is calibrated.
     */

    private static final boolean TABLE_CALIBRATED = false;

    private static final double[] DISTANCES = {
            24, 36, 48, 60, 72
    };

    private static final double[] RPMS = {
            300, 400, 500, 600, 700
    };

    public static double calculateRPM(double distance) {

        if (!TABLE_CALIBRATED) {
            return 0;
        }

        if (distance <= DISTANCES[0]) {
            return RPMS[0];
        }

        int last = DISTANCES.length - 1;

        if (distance >= DISTANCES[last]) {
            return RPMS[last];
        }

        for (int i = 0; i < last; i++) {

            if (distance >= DISTANCES[i]
                    && distance <= DISTANCES[i + 1]) {

                double ratio =
                        (distance - DISTANCES[i]) /
                                (DISTANCES[i + 1] - DISTANCES[i]);

                return RPMS[i] +
                        ratio * (RPMS[i + 1] - RPMS[i]);
            }
        }

        return 0;
    }

    public static boolean isCalibrated() {
        return TABLE_CALIBRATED;
    }
}
