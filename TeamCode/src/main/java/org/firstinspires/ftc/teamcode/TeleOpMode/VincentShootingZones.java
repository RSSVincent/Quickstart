package org.firstinspires.ftc.teamcode.TeleOpMode;

// =====================================================================
// VincentShootingZones.java  --  THE FIELD MAP: every region lives HERE.
//
// This is the ONE file you edit to change WHERE things happen on the field.
// It is pure data + a little geometry (no FTC imports), so it works like a
// Python config file (zones.py) that the OpMode imports.
//
// THERE ARE THREE KINDS OF REGIONS (look for the big banners below):
//
//   SECTION 1  AIM ZONES        "Inside here the robot auto-turns to face the hive."
//   SECTION 2  VELOCITY REGIONS "Inside this area the shooter runs at THIS speed."
//   SECTION 3  DISTANCE BANDS   "Between X and Y inches from the hive, shooter speed is Z."
//
// COORDINATES: Pedro inches, same as Constants.java / TeleOpMecanumIV.
//   The field is about 144 x 144. (0,0) is a corner. Hive centers used by the
//   team code: RED (58, 72)  and  BLUE (84, 72).
//
// !!! EVERY NUMBER BELOW IS A PLACEHOLDER !!!
//   I do not have the Biobuzz field drawing, so I cannot know where your real
//   shooting areas are. Look at the field drawing, read off the corner
//   coordinates, and replace the placeholders. Until you do, the OpMode keeps
//   USE_AIM_ZONES and USE_VELOCITY_REGIONS switched OFF, so these numbers do
//   nothing on the robot.
//
// SHAPES: a region is a polygon (a list of corner points), like a Python list
// of [x, y] pairs. Zone.rect(...) is a shortcut for a rectangle. Use
// Zone.poly(...) for triangles or any other straight-edged shape.
//
// OVERLAPS: when regions overlap, the FIRST one in the list wins (like an
// if / elif chain), so put the more specific region above the general one.
//
// JAVA NOTES FOR A PYTHON PROGRAMMER:
//   * "new double[][] { {x1, y1}, {x2, y2} }"  =  [[x1, y1], [x2, y2]]
//   * "static" = belongs to the class itself (no object needed), like a
//     module-level variable or function in Python.
//   * "final"  = a constant that can't be reassigned.
//   * Items in a { ... } list are separated by commas, and a trailing comma
//     after the last item is allowed.
//   * Java needs the array's TYPE written, e.g. "Zone[]" = list of Zone.
// =====================================================================
public class VincentShootingZones {

    // =================================================================
    // THE ZONE SHAPE (polygon + optional number). You don't need to edit this
    // class; scroll down to the SECTIONS.
    // =================================================================
    public static class Zone {
        public final String name;     // shown on telemetry so you know which region you are in
        public final double value;    // used by velocity regions (ticks/sec). Ignored for aim zones.
        private final double[] xs;    // corner x values
        private final double[] ys;    // corner y values (same length as xs)

        private Zone(String name, double value, double[] xs, double[] ys) {
            this.name = name;
            this.value = value;
            this.xs = xs;
            this.ys = ys;
        }

        /** Rectangle from two opposite corners (x1,y1) and (x2,y2), in any order. */
        public static Zone rect(String name, double value,
                                double x1, double y1, double x2, double y2) {
            double left = Math.min(x1, x2), right = Math.max(x1, x2);
            double bottom = Math.min(y1, y2), top = Math.max(y1, y2);
            return new Zone(name, value,
                    new double[] { left, right, right, left },
                    new double[] { bottom, bottom, top, top });
        }

        /** Any polygon. points = {{x1,y1},{x2,y2},{x3,y3},...} listed in order around the shape. */
        public static Zone poly(String name, double value, double[][] points) {
            double[] px = new double[points.length];
            double[] py = new double[points.length];
            for (int i = 0; i < points.length; i++) {
                px[i] = points[i][0];
                py[i] = points[i][1];
            }
            return new Zone(name, value, px, py);
        }

        /**
         * Is the point (x, y) inside this shape?
         * Classic "ray casting": shoot a line sideways from the point and count
         * how many polygon edges it crosses. Odd = inside.
         */
        public boolean contains(double x, double y) {
            boolean inside = false;
            int n = xs.length;
            // j is the previous corner, i is the current one (wrapping around).
            for (int i = 0, j = n - 1; i < n; j = i++) {
                boolean edgeStraddlesY = (ys[i] > y) != (ys[j] > y);
                if (edgeStraddlesY) {
                    double xAtY = (xs[j] - xs[i]) * (y - ys[i]) / (ys[j] - ys[i]) + xs[i];
                    if (x < xAtY) {
                        inside = !inside;
                    }
                }
            }
            return inside;
        }

        /** A copy of this zone flipped left<->right: every x becomes (sumX - x). */
        public Zone mirroredX(String newName, double sumX) {
            double[] mx = new double[xs.length];
            for (int i = 0; i < xs.length; i++) {
                mx[i] = sumX - xs[i];
            }
            return new Zone(newName, value, mx, ys.clone());
        }
    }

    /** A ring around the hive: distance min..max inches  ->  shooter speed. */
    public static class Band {
        public final String name;
        public final double minInches;
        public final double maxInches;
        public final double velocity;     // shooter ticks/sec

        public Band(String name, double minInches, double maxInches, double velocity) {
            this.name = name;
            this.minInches = minInches;
            this.maxInches = maxInches;
            this.velocity = velocity;
        }

        public boolean contains(double distance) {
            return distance >= minInches && distance < maxInches;
        }
    }

    // =================================================================
    // MIRRORING RED -> BLUE
    // The team code puts the RED hive at x=58 and the BLUE hive at x=84, so a
    // mirror image swaps x for (58 + 84 - x) = (142 - x). NOT 144! Check this
    // against the field drawing; if the field is truly symmetric about a
    // different line, change the number.
    // =================================================================
    public static final double MIRROR_SUM_X = 142;

    // =================================================================
    // SECTION 1 ============  AIM ZONES  ============
    //
    //   WHERE THE ROBOT AUTO-TURNS TO FACE THE HIVE (the "turret" behavior).
    //
    //   While the robot is inside ANY zone in this list, it keeps itself
    //   pointed at the hive by itself. The driver can always take over by
    //   pushing the right stick, and holding Y aims anywhere on the field.
    //
    //   Define the RED side; BLUE is mirrored from it automatically (below).
    //   To define BLUE by hand instead, replace the mirror line with a list.
    //
    //   !!! PLACEHOLDER SHAPES: replace with the real shooting areas !!!
    // =================================================================
    public static final Zone[] AIM_ZONES_RED = {
            // Zone.rect(name, value, x1, y1, x2, y2)   (value is unused here, so 0)
            Zone.rect("PLACEHOLDER red aim area A", 0, 30, 20, 60, 60),

            // A triangle example: Zone.poly(name, value, new double[][] { {x,y}, {x,y}, {x,y} })
            Zone.poly("PLACEHOLDER red aim area B (triangle)", 0,
                    new double[][] { {60, 20}, {100, 20}, {80, 60} }),
    };

    public static final Zone[] AIM_ZONES_BLUE = mirrorAll(AIM_ZONES_RED, "blue");

    // =================================================================
    // SECTION 2 ============  VELOCITY REGIONS  ============
    //
    //   AREAS OF THE FIELD THAT HAVE THEIR OWN SHOOTER SPEED.
    //
    //   If the robot is inside one of these, the shooter runs at that zone's
    //   velocity. The number is in ENCODER TICKS PER SECOND (max about 2800
    //   for your 6000 rpm shooter), the same units as SHOOTER_VELOCITY.
    //
    //   Zone.rect(name, VELOCITY, x1, y1, x2, y2)
    //                  ^^^^^^^^ this number is the shooter speed for the area
    //
    //   Priority when more than one thing could set the speed:
    //     1) a velocity REGION from this section       (first match wins)
    //     2) a DISTANCE BAND from section 3
    //     3) the interpolated lookup table (USE_LOOKUP) in the OpMode
    //     4) the manual SHOOTER_VELOCITY in Panels
    //
    //   !!! PLACEHOLDER SHAPES AND SPEEDS: measure real shots and replace !!!
    // =================================================================
    public static final Zone[] VELOCITY_REGIONS_RED = {
            Zone.rect("PLACEHOLDER red close", 1300, 40, 40, 60, 60),   // small, specific area first
            Zone.rect("PLACEHOLDER red far",   1700, 30, 20, 60, 40),
            Zone.poly("PLACEHOLDER red triangle", 1900, new double[][] { {60, 20}, {100, 20}, {80, 60} }),
    };

    public static final Zone[] VELOCITY_REGIONS_BLUE = mirrorAll(VELOCITY_REGIONS_RED, "blue");

    // =================================================================
    // SECTION 3 ============  DISTANCE BANDS  ============
    //
    //   SHOOTER SPEED BY DISTANCE FROM THE HIVE (rings, not map areas).
    //
    //   new Band(name, fromInches, toInches, velocity)
    //   Same for both alliances because it measures distance to YOUR hive.
    //   A band includes its "from" distance and excludes its "to" distance.
    //   Used only when no velocity REGION (section 2) matches.
    //
    //   !!! PLACEHOLDER SPEEDS: measure real shots and replace !!!
    // =================================================================
    public static final Band[] DISTANCE_BANDS = {
            new Band("PLACEHOLDER 0-36 in",   0, 36,  1100),
            new Band("PLACEHOLDER 36-60 in",  36, 60, 1400),
            new Band("PLACEHOLDER 60-84 in",  60, 84, 1700),
    };

    // =================================================================
    // ===== END OF THE PARTS YOU EDIT. The helpers below are used by the OpMode. =====
    // =================================================================

    /** Which aim zone (if any) contains the robot? Returns null when outside all of them. */
    public static Zone findAimZone(boolean isRed, double x, double y) {
        return findZone(isRed ? AIM_ZONES_RED : AIM_ZONES_BLUE, x, y);
    }

    /** Which velocity region (if any) contains the robot? Returns null when outside all of them. */
    public static Zone findVelocityRegion(boolean isRed, double x, double y) {
        return findZone(isRed ? VELOCITY_REGIONS_RED : VELOCITY_REGIONS_BLUE, x, y);
    }

    /** Which distance band (if any) contains this distance? Returns null if none. */
    public static Band findBand(double distance) {
        for (Band band : DISTANCE_BANDS) {          // "for (Band b : list)" = Python "for b in list:"
            if (band.contains(distance)) {
                return band;
            }
        }
        return null;                                // null = Python None
    }

    private static Zone findZone(Zone[] zones, double x, double y) {
        for (Zone zone : zones) {
            if (zone.contains(x, y)) {
                return zone;                        // first match wins
            }
        }
        return null;
    }

    private static Zone[] mirrorAll(Zone[] zones, String label) {
        Zone[] result = new Zone[zones.length];
        for (int i = 0; i < zones.length; i++) {
            result[i] = zones[i].mirroredX(zones[i].name.replace("red", label), MIRROR_SUM_X);
        }
        return result;
    }
}
