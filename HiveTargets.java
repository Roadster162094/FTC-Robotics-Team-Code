package org.firstinspires.ftc.teamcode.hive;

/**
 * Where the hives are, in Pedro field coordinates (inches, same system as autos/poses.java).
 *
 * There are 2 hives per alliance. Fill in the NaN placeholders below with the real coordinates.
 * While a hive is still NaN, the teleop refuses to aim at it (and says so on telemetry) rather
 * than aiming somewhere random.
 */
public final class HiveTargets {

    private HiveTargets() {}

    public enum Alliance { RED, BLUE }

    public static final class Hive {
        public final String name;
        public final double x;   // inches
        public final double y;   // inches

        public Hive(String name, double x, double y) {
            this.name = name;
            this.x = x;
            this.y = y;
        }

        public boolean isSet() {
            return !Double.isNaN(x) && !Double.isNaN(y);
        }
    }

    // ===================== FILL THESE IN =====================
    public static final Hive[] RED = {
            new Hive("Red hive 1", Double.NaN, Double.NaN),
            new Hive("Red hive 2", Double.NaN, Double.NaN)
    };

    public static final Hive[] BLUE = {
            new Hive("Blue hive 1", Double.NaN, Double.NaN),
            new Hive("Blue hive 2", Double.NaN, Double.NaN)
    };
    // =========================================================

    public static Hive[] forAlliance(Alliance alliance) {
        return alliance == Alliance.BLUE ? BLUE : RED;
    }

    /** Closest hive (that has coordinates) to the given robot position, or null if none are set. */
    public static Hive nearest(Hive[] hives, double robotX, double robotY) {
        Hive best = null;
        double bestDist = Double.MAX_VALUE;
        for (Hive h : hives) {
            if (!h.isSet()) continue;
            double d = Math.hypot(h.x - robotX, h.y - robotY);
            if (d < bestDist) {
                bestDist = d;
                best = h;
            }
        }
        return best;
    }
}
