package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.hive.HiveAimer;
import org.firstinspires.ftc.teamcode.hive.HiveTargets;
import org.firstinspires.ftc.teamcode.hive.HiveTargets.Alliance;
import org.firstinspires.ftc.teamcode.hive.HiveTargets.Hive;
import org.firstinspires.ftc.teamcode.hive.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.shooter.BioBuzzDipShooter;
import org.firstinspires.ftc.teamcode.shooter.BioBuzzShooter;

/**
 * BioBuzzMultiPlayerDipShooter + "lock onto the hive and shoot".
 *
 * =========================================================================
 * BEFORE THE MATCH (INIT, gamepad 1):
 * =========================================================================
 *  - B = RED alliance, X = BLUE alliance  (REQUIRED if the auto did not already set it)
 *  - Y = ignore the position left over from auto and use DEFAULT_START_POSE instead
 *
 * =========================================================================
 * GAMEPAD 1 (DRIVER):
 * =========================================================================
 *  - Sticks           : field-centric drive / strafe / turn
 *  - Left Bumper      : toggle slow mode
 *  - HOLD Left Trigger: AIM + SHOOT. Robot turns the shooter at the hive (you keep driving/strafing),
 *                       the flywheel pre-spins, and balls are fed automatically once locked on.
 *  - D-pad Left/Right : force hive 1 / hive 2 of your alliance.   D-pad Down: auto-pick nearest (default)
 *  - Back + Y         : re-zero field position to RELOCALIZE_POSE (only with the robot squared up there!)
 *  - A / B            : arm down / up (placeholder, same as before)
 * =========================================================================
 * GAMEPAD 2 (OPERATOR): unchanged
 *  - A: eject toggle, B: intake toggle, HOLD Right Trigger: manual shoot (no aiming)
 * =========================================================================
 */
@TeleOp(name = "Hive Lock: Multi Player (Dip Shooter)", group = "AndroidStudio")
public class BioBuzzHiveLockTeleOp extends OpMode {

    // ==========================================
    // HARDWARE
    // ==========================================
    private DcMotor leftFrontDrive, leftBackDrive, rightFrontDrive, rightBackDrive;
    private DcMotor intake;
    private DcMotorEx launcher;
    private CRServo leftIntakeServo, rightIntakeServo, windmillServo;
    private DcMotorEx armMotor;

    private Follower follower;
    private final HiveAimer aimer = new HiveAimer();

    // ==========================================
    // TUNING / CONFIG
    // ==========================================
    public static final int    ARM_UP_TICKS   = 0;
    public static final int    ARM_DOWN_TICKS = 150;  // PLACEHOLDER, same as Solo2TipAuto
    public static final double ARM_POWER      = 0.6;
    public static final double SLOW_MODE_FACTOR   = 0.7;
    public static final double DEADBAND_THRESHOLD = 0.05;
    public static final double TRIGGER_THRESHOLD  = 0.5;
    private static final double INTAKE_EJECT_POWER = 0.85;
    private static final int FIRED_RUMBLE_MS = 200;
    private static final int FAULT_RUMBLE_MS = 600;
    private static final int LOCK_RUMBLE_MS  = 120;

    /** true = balls feed by themselves once locked on. false = you still need gamepad 2's trigger to fire. */
    private static final boolean AUTO_FIRE_WHEN_LOCKED = true;

    /**
     * Manual turning sign. Pedro's own Tests code uses -right_stick_x (turn + = counter-clockwise).
     * If pushing the right stick right turns the robot counter-clockwise, flip this to +1.
     */
    private static final double TURN_STICK_SIGN = -1.0;

    // Field position the robot starts TeleOp at when the auto did not hand one over (same as autos/poses.java).
    private static final Pose DEFAULT_START_POSE = PoseFactory.degrees().of(56.2532, 7.7468, 90);
    // Where "Back + Y" puts the robot. Change to a spot your drivers can reliably square up against.
    private static final Pose RELOCALIZE_POSE = DEFAULT_START_POSE;

    /**
     * Field heading (degrees) the DRIVER considers "forward" on the stick, per alliance.
     * Pedro: 0 = +x, 90 = +y. If forward-stick drives the wrong way, change these.
     */
    private static final double DRIVER_FORWARD_DEG_RED  = 90.0;
    private static final double DRIVER_FORWARD_DEG_BLUE = 90.0;

    // ==========================================
    // STATE
    // ==========================================
    private boolean slowModeActive = false;
    private boolean lastBumperState = false;

    private enum IntakeState { OFF, INTAKING, EJECTING }
    private IntakeState currentIntakeState = IntakeState.OFF;
    private double intakePower = 0.0;
    private boolean lastAState = false;
    private boolean lastBState = false;

    private enum LaunchState { IDLE, SPINNING_UP, FEEDING, CLEARING, STOPPING }
    private LaunchState currentLaunchState = LaunchState.IDLE;
    private double stateStartTime = 0.0;
    private int shotsFired = 0;
    private boolean spinUpFault = false;

    // Hive aiming
    private Alliance alliance = null;
    private boolean usingAutoPose = false;
    private int hiveChoice = -1;          // -1 = nearest, 0/1 = forced
    private Hive activeHive = null;
    private boolean aimHeld = false;
    private boolean lastAimHeld = false;
    private boolean aimActive = false;    // aiming AND we have a valid target
    private boolean lastLocked = false;
    private boolean lastRelocalizeCombo = false;
    private String aimMessage = "";

    // ==========================================
    // LIFECYCLE
    // ==========================================
    @Override
    public void init() {
        leftFrontDrive   = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive  = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive    = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive   = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake           = hardwareMap.get(DcMotor.class, "intake");
        launcher         = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo    = hardwareMap.get(CRServo.class, "windmill_servo");
        leftIntakeServo  = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");

        armMotor = hardwareMap.get(DcMotorEx.class, "arm_motor");
        armMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        armMotor.setZeroPowerBehavior(BRAKE);

        follower = Constants.create(hardwareMap);

        // Starting field position: from the auto if it left one, otherwise the default
        alliance = PoseStorage.alliance;
        if (PoseStorage.pose != null) {
            follower.setPose(PoseStorage.pose);
            usingAutoPose = true;
        } else {
            follower.setPose(DEFAULT_START_POSE);
            usingAutoPose = false;
        }
        follower.update();

        // Same motor setup as the original teleop
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        moveArm(ARM_UP_TICKS);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        if (gamepad1.b) alliance = Alliance.RED;
        if (gamepad1.x) alliance = Alliance.BLUE;

        if (gamepad1.y) {
            // Ignore whatever the last auto left behind
            PoseStorage.clear();
            follower.setPose(DEFAULT_START_POSE);
            follower.update();
            usingAutoPose = false;
        }

        telemetry.addData("ALLIANCE", alliance == null ? "!!! NOT SET: press B (red) or X (blue) !!!" : alliance);
        telemetry.addData("Start position", usingAutoPose ? "from AUTO" : "DEFAULT start pose (press Y to force this)");
        telemetry.addData("Pose", "x=%.1f y=%.1f h=%.1f deg",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        warnIfHivesMissing();
        telemetry.update();
    }

    @Override
    public void start() {}

    @Override
    public void loop() {
        handleDrivetrain();   // also decides aimActive / aimer lock
        handleIntake();
        handleLauncher();
        applyIntakePower();
        updateTelemetry();
    }

    @Override
    public void stop() {
        armMotor.setPower(0);
        launcher.setVelocity(0);
        intake.setPower(0);
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);
    }

    private void moveArm(int ticks) {
        armMotor.setTargetPosition(ticks);
        armMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        armMotor.setPower(ARM_POWER);
    }

    // ==========================================
    // SUBSYSTEM 1: DRIVETRAIN + HIVE AIM
    // ==========================================
    private void handleDrivetrain() {
        // Slow mode toggle
        if (gamepad1.left_bumper && !lastBumperState) {
            slowModeActive = !slowModeActive;
        }
        lastBumperState = gamepad1.left_bumper;
        double driveSpeed = slowModeActive ? SLOW_MODE_FACTOR : 1.0;

        // Re-zero position (deliberate two-button combo so it can't happen by accident)
        boolean combo = gamepad1.back && gamepad1.y;
        if (combo && !lastRelocalizeCombo) {
            follower.setPose(RELOCALIZE_POSE);
        }
        lastRelocalizeCombo = combo;

        Pose pose = follower.pose();

        double forward = cleanInput(-gamepad1.left_stick_y) * driveSpeed;
        double strafe  = cleanInput(-gamepad1.left_stick_x) * driveSpeed;
        double turn    = cleanInput(gamepad1.right_stick_x) * driveSpeed * TURN_STICK_SIGN;

        // ---------- hive selection (D-pad) ----------
        if (gamepad1.dpad_left)  hiveChoice = 0;
        if (gamepad1.dpad_right) hiveChoice = 1;
        if (gamepad1.dpad_down)  hiveChoice = -1;

        // ---------- aiming ----------
        aimHeld = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        aimActive = false;
        aimMessage = "";

        if (aimHeld) {
            if (alliance == null) {
                aimMessage = "ALLIANCE NOT SET (INIT: B=red, X=blue)";
            } else {
                Hive[] hives = HiveTargets.forAlliance(alliance);
                // Pick the target when the trigger is first pressed (or when D-pad forces one)
                if (!lastAimHeld || hiveChoice >= 0) {
                    activeHive = (hiveChoice >= 0)
                            ? hives[Math.min(hiveChoice, hives.length - 1)]
                            : HiveTargets.nearest(hives, pose.x(), pose.y());
                }
                if (activeHive == null || !activeHive.isSet()) {
                    aimMessage = "HIVE COORDINATES NOT SET in HiveTargets.java";
                } else {
                    turn = aimer.update(pose, activeHive, getRuntime());  // overrides the right stick
                    aimActive = true;
                }
            }
            if (!aimActive && !lastAimHeld) {
                gamepad1.rumble(FAULT_RUMBLE_MS);  // tell the driver aim is not available
            }
        }
        if (!aimActive) {
            aimer.reset();
        }
        lastAimHeld = aimHeld;

        // Short buzz the moment we lock on
        if (aimActive && aimer.locked && !lastLocked) {
            gamepad1.rumble(LOCK_RUMBLE_MS);
        }
        lastLocked = aimActive && aimer.locked;

        // ---------- field-centric drive ----------
        double driverForwardDeg = (alliance == Alliance.BLUE) ? DRIVER_FORWARD_DEG_BLUE : DRIVER_FORWARD_DEG_RED;
        double driveHeading = pose.heading() - Math.toRadians(driverForwardDeg);

        DrivePowers powers = ManualDrive.fieldCentric(forward, strafe, turn, driveHeading);
        follower.manual(powers);
        follower.update();   // exactly once per loop
    }

    private double cleanInput(double value) {
        if (Math.abs(value) < DEADBAND_THRESHOLD) return 0.0;
        return value * Math.abs(value);
    }

    // ==========================================
    // SUBSYSTEM 2: INTAKE (unchanged)
    // ==========================================
    private void handleIntake() {
        // Placeholder arm control, unchanged
        if (gamepad1.a) {
            moveArm(ARM_DOWN_TICKS);
        } else if (gamepad1.b) {
            moveArm(ARM_UP_TICKS);
        }

        boolean aPressed = gamepad2.a && !lastAState;
        boolean bPressed = gamepad2.b && !lastBState;
        lastAState = gamepad2.a;
        lastBState = gamepad2.b;

        if (bPressed) {
            currentIntakeState = (currentIntakeState == IntakeState.INTAKING) ? IntakeState.OFF : IntakeState.INTAKING;
        } else if (aPressed) {
            currentIntakeState = (currentIntakeState == IntakeState.EJECTING) ? IntakeState.OFF : IntakeState.EJECTING;
        }

        switch (currentIntakeState) {
            case INTAKING: intakePower = INTAKE_EJECT_POWER;  break;
            case EJECTING: intakePower = -INTAKE_EJECT_POWER; break;
            case OFF:
            default:       intakePower = 0.0;                 break;
        }
    }

    private void applyIntakePower() {
        double clampedPower = Math.max(-1.0, Math.min(1.0, intakePower));
        intake.setPower(clampedPower);
        leftIntakeServo.setPower(clampedPower);
        rightIntakeServo.setPower(clampedPower);
    }

    // ==========================================
    // SUBSYSTEM 3: DIP-BASED LAUNCHER
    // Same state machine as before. "held" now means: operator trigger OR (aiming AND locked on).
    // The flywheel also pre-spins while the aim trigger is held, so it is ready when the lock lands.
    // ==========================================
    private void handleLauncher() {
        boolean manualShoot = gamepad2.right_trigger > TRIGGER_THRESHOLD;
        boolean autoShoot = AUTO_FIRE_WHEN_LOCKED && aimActive && aimer.locked;
        boolean held = manualShoot || autoShoot;

        double now = getRuntime();
        double velocity = launcher.getVelocity();
        int target = BioBuzzShooter.LAUNCHER_TARGET_VELOCITY;

        switch (currentLaunchState) {
            case IDLE:
                if (held) {
                    launcher.setVelocity(target);
                    shotsFired = 0;
                    spinUpFault = false;
                    enterState(LaunchState.SPINNING_UP, now);
                } else {
                    // Pre-spin while aiming so the flywheel is already at speed when we lock on
                    launcher.setVelocity(aimActive ? target : 0);
                }
                break;

            case SPINNING_UP:
                if (!held) {
                    currentLaunchState = LaunchState.STOPPING;
                    break;
                }
                launcher.setVelocity(target);
                if (Math.abs(velocity - target) <= BioBuzzDipShooter.VELOCITY_TOLERANCE) {
                    spinUpFault = false;
                    enterState(LaunchState.FEEDING, now);
                } else if (!spinUpFault && now - stateStartTime > BioBuzzShooter.SPIN_UP_TIMEOUT) {
                    spinUpFault = true;
                    rumbleBoth(FAULT_RUMBLE_MS);
                }
                break;

            case FEEDING:
                if (!held) {
                    currentLaunchState = LaunchState.STOPPING;
                    break;
                }
                launcher.setVelocity(target);
                if (velocity < target - BioBuzzDipShooter.SHOT_DIP) {
                    shotsFired++;
                    enterState(LaunchState.CLEARING, now);
                } else if (now - stateStartTime > BioBuzzDipShooter.FEED_TIMEOUT) {
                    enterState(LaunchState.SPINNING_UP, now);
                }
                break;

            case CLEARING:
                if (!held) {
                    currentLaunchState = LaunchState.STOPPING;
                    break;
                }
                launcher.setVelocity(target);
                if ((now - stateStartTime) * 1000.0 >= BioBuzzDipShooter.SHOT_CLEAR_MS) {
                    enterState(LaunchState.SPINNING_UP, now);
                }
                break;

            case STOPPING:
                // Keep the flywheel turning if we are still aiming (lock may just have flickered)
                launcher.setVelocity(aimActive ? target : 0);
                if (shotsFired > 0) {
                    rumbleBoth(FIRED_RUMBLE_MS);
                }
                currentLaunchState = LaunchState.IDLE;
                break;
        }

        boolean feeding = currentLaunchState == LaunchState.FEEDING
                || currentLaunchState == LaunchState.CLEARING;
        windmillServo.setPower(feeding ? BioBuzzShooter.FEED_POWER : 0);
        if (feeding) {
            intakePower = -BioBuzzShooter.FEED_POWER;
        }
    }

    private void enterState(LaunchState next, double now) {
        currentLaunchState = next;
        stateStartTime = now;
    }

    private void rumbleBoth(int durationMs) {
        gamepad1.rumble(durationMs);
        gamepad2.rumble(durationMs);
    }

    // ==========================================
    // TELEMETRY
    // ==========================================
    private void warnIfHivesMissing() {
        for (Alliance a : Alliance.values()) {
            for (Hive h : HiveTargets.forAlliance(a)) {
                if (!h.isSet()) {
                    telemetry.addData("WARNING", h.name + " has no coordinates (HiveTargets.java)");
                }
            }
        }
    }

    private void updateTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("DRIVE MODE", slowModeActive ? "SLOW" : "NORMAL");
        telemetry.addData("Pose", "x=%.1f y=%.1f h=%.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));

        if (aimHeld) {
            if (aimActive) {
                telemetry.addData("AIM", "%s | %s | err %.1f deg | %.0f in",
                        activeHive.name, aimer.locked ? "LOCKED" : "turning...",
                        Math.toDegrees(aimer.errorRad), aimer.distanceIn);
            } else {
                telemetry.addData("AIM", "UNAVAILABLE: " + aimMessage);
            }
        } else {
            telemetry.addData("AIM", "off (hold LEFT TRIGGER) | hive select: "
                    + (hiveChoice < 0 ? "nearest" : "hive " + (hiveChoice + 1)));
        }

        telemetry.addData("INTAKE", currentIntakeState);
        telemetry.addData("LAUNCHER", currentLaunchState);
        telemetry.addData("Flywheel", "%.0f / %d ticks/s", launcher.getVelocity(), BioBuzzShooter.LAUNCHER_TARGET_VELOCITY);
        telemetry.addData("Shots this hold", shotsFired);
        telemetry.update();
    }
}