package org.firstinspires.ftc.teamcode.hive;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;

/**
 * Turns "where am I and where is the hive" into a turning power that points the shooter at it.
 *
 * How it works:
 *  1. Pedro (via the Pinpoint) tells us the robot's field position (x, y) and heading.
 *  2. atan2(hiveY - y, hiveX - x) is the compass direction from the robot to the hive.
 *  3. Our shooter is on the robot's BACK, so the robot's heading must be that direction minus 180 deg.
 *  4. The difference between that heading and the real heading is the error. A small PD controller
 *     turns the error into a turn power. The driver keeps full control of driving/strafing.
 *
 * Pure math, no hardware, so it can be tuned/tested without touching the rest of the code.
 * All constants are plain public statics so they are easy to tweak.
 */
public class HiveAimer {

    // ---- Which way the shooter points relative to the robot's front (degrees, CCW positive) ----
    // 180 = shooter on the back. Use 0 if it is on the front.
    public static double SHOOTER_OFFSET_DEG = 180.0;

    // ---- Controller tuning (start here, then tune on the field) ----
    public static double KP            = 1.6;   // turn power per radian of error
    public static double KD            = 0.12;  // damping, stops overshoot. Raise if it oscillates
    public static double MAX_TURN      = 0.60;  // never turn faster than this while aiming
    public static double MIN_TURN      = 0.05;  // smallest push that actually moves the chassis

    // ---- "Locked on" definition ----
    public static double LOCK_TOL_DEG        = 2.0;   // within this = locked
    public static double UNLOCK_TOL_DEG      = 4.0;   // must drift past this to lose the lock (hysteresis)
    public static double LOCK_MAX_RATE_DEG_S = 25.0;  // and must be turning slower than this to lock

    // ---- If the robot spins AWAY from the hive when aiming, flip this to -1 ----
    public static double TURN_SIGN = 1.0;

    // ---- Results of the last update(), for telemetry ----
    public double targetHeadingRad = 0;
    public double errorRad = 0;
    public double distanceIn = 0;
    public boolean locked = false;

    private double lastErrorRad = 0;
    private double lastTimeSec = 0;
    private boolean hasLast = false;

    /** Call when aiming stops (or the target changes) so stale data is not used next time. */
    public void reset() {
        hasLast = false;
        locked = false;
    }

    /**
     * @param pose    robot pose from follower.pose() (inches, radians)
     * @param hive    target hive (must have coordinates set)
     * @param nowSec  any monotonically increasing time in seconds (e.g. getRuntime())
     * @return turn power for DrivePowers / ManualDrive (+ = counter-clockwise)
     */
    public double update(Pose pose, HiveTargets.Hive hive, double nowSec) {
        double dx = hive.x - pose.x();
        double dy = hive.y - pose.y();
        distanceIn = Math.hypot(dx, dy);

        double bearingToHive = Math.atan2(dy, dx);
        targetHeadingRad = Angle.normalizeSigned(bearingToHive - Math.toRadians(SHOOTER_OFFSET_DEG));
        errorRad = Angle.normalizeSigned(targetHeadingRad - pose.heading());

        // Error rate (rad/s) for the damping term and for the "settled" check
        double rate = 0;
        if (hasLast) {
            double dt = nowSec - lastTimeSec;
            if (dt > 1e-3) {
                rate = Angle.normalizeSigned(errorRad - lastErrorRad) / dt;
            }
        }
        lastErrorRad = errorRad;
        lastTimeSec = nowSec;
        hasLast = true;

        // Lock logic with hysteresis so it does not flicker at the edge
        double errDeg = Math.toDegrees(Math.abs(errorRad));
        double rateDeg = Math.toDegrees(Math.abs(rate));
        if (!locked) {
            locked = errDeg < LOCK_TOL_DEG && rateDeg < LOCK_MAX_RATE_DEG_S;
        } else if (errDeg > UNLOCK_TOL_DEG) {
            locked = false;
        }

        // PD controller
        double turn = KP * errorRad + KD * rate;
        turn = Math.max(-MAX_TURN, Math.min(MAX_TURN, turn));

        // Not yet locked: make sure the command is big enough to overcome friction
        if (!locked && errDeg > LOCK_TOL_DEG && Math.abs(turn) < MIN_TURN) {
            turn = Math.signum(errorRad) * MIN_TURN;
        }
        return turn * TURN_SIGN;
    }
}