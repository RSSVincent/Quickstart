package org.firstinspires.ftc.teamcode.TeleOpMode;

// =====================================================================
// VincentAimLogic.java  --  the "math brain" of the auto-aim.
//
// WHY A SEPARATE FILE?
//   This file has NO FTC imports. It is just math: angles, a turn
//   controller, a distance->velocity lookup, and a "ready" timer.
//   Think of it like a Python module (aim_logic.py) full of helper
//   functions that VincentAutoAimTeleOp.java imports and calls.
//   Keeping it separate means we can test it on a normal computer
//   without a robot.
//
// JAVA vs PYTHON CHEAT SHEET (for this file)
//   * "static" method  = a plain function you call as VincentAimLogic.name(...)
//     (like a module-level def in Python, no "self" needed).
//   * "double"         = a Python float.
//   * "boolean"        = a Python bool (true / false, lowercase).
//   * "double[]"       = a Python list of floats (but fixed length).
//   * Every variable needs its type written first:  double x = 5;
//   * "private" = only this class may touch it; "public" = anyone may.
//   * Statements end with a semicolon ;   Blocks use { } not indentation.
//   * "class Foo { ... }" inside another class = a "nested class". We use
//     two of them (TurnController and ReadyChecker). They work like
//     Python classes: you make one with "new TurnController()" and it
//     remembers its own variables between calls (like self.x).
// =====================================================================
public class VincentAimLogic {

    // -----------------------------------------------------------------
    // 1. ANGLE HELPERS  (all angles are in RADIANS, like Pedro Pathing)
    // -----------------------------------------------------------------

    /**
     * Wrap any angle into the range -PI .. +PI.
     * Why: heading 359 degrees and -1 degree are the same direction.
     * Without this the robot might spin 358 degrees the long way round!
     * (atan2(sin, cos) is a neat trick that always gives -PI..PI.)
     */
    public static double normalizeAngle(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    /** Straight-line distance (inches) from the robot to the target. */
    public static double distanceTo(double robotX, double robotY,
                                    double targetX, double targetY) {
        // Math.hypot(a, b) = sqrt(a*a + b*b)  (Python: math.hypot)
        return Math.hypot(targetX - robotX, targetY - robotY);
    }

    /**
     * The compass direction (radians) the robot must FACE to point at the
     * target. Same convention as Pedro: 0 = +X axis, positive = counter-
     * clockwise (CCW).
     * Python equivalent: math.atan2(dy, dx)  (note: y first, then x!)
     */
    public static double headingTo(double robotX, double robotY,
                                   double targetX, double targetY) {
        return Math.atan2(targetY - robotY, targetX - robotX);
    }

    /** Keep a number between a minimum and maximum (Python: max(lo, min(hi, v))). */
    public static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    /**
     * FIELD-CENTRIC DRIVING: convert the left-stick push into "drive" and "strafe"
     * for the wheels, so that pushing the stick toward the far wall always moves the
     * robot toward the far wall, no matter which way the robot is facing.
     * This is what keeps the robot drivable while the auto-aim spins it like a turret.
     *
     * @param stickX             left stick sideways, + = right
     * @param stickY             left stick forward,  + = up (flip FTC's -left_stick_y first!)
     * @param driverForwardDeg   field direction (degrees, Pedro convention) that "stick up"
     *                           means. 90 = toward +Y, which matches TeleOpMecanumIV.
     * @param robotHeading       robot heading in radians (Pedro, CCW positive)
     * @return {drive, strafe}   drive + = robot forward, strafe + = robot right
     */
    public static double[] fieldCentric(double stickX, double stickY,
                                        double driverForwardDeg, double robotHeading) {
        // Step 1: stick direction -> field direction (rotate by how the driver is facing).
        double a = Math.toRadians(driverForwardDeg - 90);
        double fieldX = stickX * Math.cos(a) - stickY * Math.sin(a);
        double fieldY = stickX * Math.sin(a) + stickY * Math.cos(a);

        // Step 2: field direction -> robot direction (rotate the other way by the heading).
        double drive  = fieldX * Math.cos(robotHeading) + fieldY * Math.sin(robotHeading);
        double strafe = fieldX * Math.sin(robotHeading) - fieldY * Math.cos(robotHeading);
        return new double[] { drive, strafe };   // Python: return [drive, strafe]
    }

    // -----------------------------------------------------------------
    // 2. DISTANCE -> VELOCITY LOOKUP TABLE  (linear interpolation)
    // -----------------------------------------------------------------

    /**
     * Look up a value in a table, blending between the two nearest rows.
     *
     * Example: xs = {24, 36, 48}, ys = {1000, 1200, 1400}
     *   x = 36 -> 1200 (exact row)
     *   x = 42 -> 1300 (halfway between 1200 and 1400)
     *   x = 10 -> 1000 (below the table: clamp to the first row)
     *   x = 99 -> 1400 (above the table: clamp to the last row)
     *
     * Python equivalent: numpy.interp(x, xs, ys)
     * REQUIREMENT: xs must be sorted from small to large, and xs / ys the
     * same length.
     */
    public static double lookup(double x, double[] xs, double[] ys) {
        int last = xs.length - 1;               // index of the last row

        // Below the first row or above the last row: stick to the end values.
        if (x <= xs[0])    return ys[0];
        if (x >= xs[last]) return ys[last];

        // Find which two rows x sits between, then blend.
        // "for (int i = 0; i < last; i++)" is Python's "for i in range(last):"
        for (int i = 0; i < last; i++) {
            if (x <= xs[i + 1]) {
                // fraction = how far (0..1) we are from row i to row i+1
                double fraction = (x - xs[i]) / (xs[i + 1] - xs[i]);
                return ys[i] + fraction * (ys[i + 1] - ys[i]);
            }
        }
        return ys[last];   // never reached, but Java wants a return at the end
    }

    // -----------------------------------------------------------------
    // 3. TURN CONTROLLER  (a "PD" controller with a minimum-power kick)
    // -----------------------------------------------------------------
    //
    // WHAT IT DOES: you give it the heading ERROR (how many radians the
    // robot still has to turn) and it gives back a turn POWER.
    //
    //   P (proportional): big error -> big power, small error -> small power.
    //   D (derivative):   looks at how FAST the error is shrinking and eases
    //                     off the power so the robot doesn't overshoot and
    //                     wobble back and forth. (It is the "brake".)
    //   kS (static):      a small extra push so the robot actually moves when
    //                     the error is small (motors need some minimum power
    //                     to beat friction).
    //
    // SIGN CONVENTION: the output has the SAME sign as the error.
    //   error > 0  means "target is to my LEFT, I must turn CCW"  -> output > 0
    // The OpMode then converts that into the right motor direction.
    //
    // Python equivalent: a class with __init__ storing last_error and an
    // update(error, dt) method.
    public static class TurnController {

        // These two variables are this object's "memory" (self.last_error
        // and self.has_last in Python).
        private double lastError = 0;
        private boolean hasLast = false;

        /** Forget the past. Call when aiming starts so the first D term isn't a huge spike. */
        public void reset() {
            hasLast = false;
        }

        /**
         * @param error       radians still to turn (target heading minus robot heading, wrapped)
         * @param dt          seconds since the previous call
         * @param kP          proportional gain (power per radian of error)
         * @param kD          derivative gain (power per radian/second)
         * @param kS          minimum "get moving" power
         * @param maxPower    never output more than this (safety cap), 0..1
         * @param deadband    if |error| is smaller than this (radians) output 0 (we are "aimed")
         * @return a power from -maxPower to +maxPower, same sign as the error
         */
        public double update(double error, double dt,
                             double kP, double kD, double kS,
                             double maxPower, double deadband) {
            return update(error, dt, kP, kD, kS, maxPower, deadband, 0);   // no feedforward
        }

        /**
         * Same as above plus a FEEDFORWARD term (this is what makes it feel like a turret).
         *
         * @param feedforward extra turn power added on top of the PD result, in the same
         *                    sign convention. The OpMode passes  kV * (how fast the direction
         *                    to the hive is rotating).  When you drive past the hive the
         *                    hive's direction sweeps around; feedforward turns the robot at
         *                    that sweep speed ahead of time so the P term doesn't have to
         *                    trail behind with a permanent error.
         */
        public double update(double error, double dt,
                             double kP, double kD, double kS,
                             double maxPower, double deadband,
                             double feedforward) {

            // D term: how quickly is the error changing? (error units per second)
            double derivative = 0;
            if (hasLast && dt > 0.001) {          // skip the very first loop and silly dt values
                derivative = (error - lastError) / dt;
            }
            lastError = error;
            hasLast = true;

            // Close enough: stop turning (also avoids buzzing around zero).
            if (Math.abs(error) < deadband) {
                return 0;
            }

            // The actual PD formula, plus feedforward.
            double output = kP * error + kD * derivative + feedforward;

            // Add the minimum-power kick in whichever direction we are going.
            // Math.signum(x) is -1, 0 or +1 (like Python: (x > 0) - (x < 0)).
            output += Math.signum(output) * kS;

            // Safety cap.
            return clamp(output, -maxPower, maxPower);
        }
    }

    // -----------------------------------------------------------------
    // 4. READY CHECKER  ("is it safe to feed a ball right now?")
    // -----------------------------------------------------------------
    //
    // The OpMode works out two yes/no answers every loop:
    //   strictOk : everything is inside the TIGHT tolerances
    //   looseOk  : everything is inside the LOOSE tolerances
    //
    // Rules (this is called "hysteresis"):
    //   * To BECOME ready, strictOk must stay true for holdSeconds in a row.
    //     (Prevents a lucky one-loop flash of "ready" while still wobbling.)
    //   * Once ready, we STAY ready until looseOk becomes false.
    //     (When a ball is fed through the shooter its speed dips a little.
    //      Without the looser "stay" rule, ready would flicker off after
    //      every shot and the feed would stutter.)
    public static class ReadyChecker {

        private boolean ready = false;      // self.ready
        private double goodSeconds = 0;     // self.good_seconds (how long strictOk has been true)

        public void reset() {
            ready = false;
            goodSeconds = 0;
        }

        /**
         * Call once per loop.
         * @return true if it is OK to feed a ball
         */
        public boolean update(boolean strictOk, boolean looseOk,
                              double dt, double holdSeconds) {
            if (ready) {
                // Already ready: only lose it when we leave the LOOSE window.
                if (!looseOk) {
                    ready = false;
                    goodSeconds = 0;
                }
            } else {
                // Not ready yet: count how long we've been inside the TIGHT window.
                if (strictOk) {
                    goodSeconds += dt;
                    if (goodSeconds >= holdSeconds) {
                        ready = true;
                    }
                } else {
                    goodSeconds = 0;        // slipped out: start the count again
                }
            }
            return ready;
        }
    }
}
