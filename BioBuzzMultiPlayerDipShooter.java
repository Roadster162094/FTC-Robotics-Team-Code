/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:
 *
 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.
 *
 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.shooter.BioBuzzDipShooter;
import org.firstinspires.ftc.teamcode.shooter.BioBuzzShooter;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Variant of BioBuzzMultiPlayer whose launcher uses the dip-shooter strategy
 * (see BioBuzzDipShooter) as a non-blocking state machine, so driving keeps working while shooting.
 *
 * =========================================================================
 * GAMEPAD 1 (DRIVER) CONTROLS & BINDINGS:
 * =========================================================================
 *  - Left Stick (Y)   : Drive Forward / Backward (deadbanded & squared curve)
 *  - Left Stick (X)   : Strafe Left / Right (deadbanded & squared curve)
 *  - Right Stick (X)  : Turn Clockwise / Counter-Clockwise (deadbanded & squared)
 *  - Left Bumper      : Toggle Slow Mode (Switches between 100% and 30% speed)
 * =========================================================================
 * GAMEPAD 2 (OPERATOR) CONTROLS & BINDINGS:
 * =========================================================================
 *  - Button 'A'       : Toggle Intake (Press once: INTAKE ON / Press again: OFF)
 *  - Button 'B'       : Toggle Eject (Press once: REVERSE ON to unjam / Press again: OFF)
 *  - Right Trigger    : HOLD to shoot. Keeps firing ball after ball until released.
 * =========================================================================
 *
 * Launcher logic (per ball, repeated while the trigger is held):
 *  1. SPINNING_UP: wait until the flywheel is within VELOCITY_TOLERANCE of target.
 *  2. FEEDING: run the feeder until the flywheel speed dips by SHOT_DIP (ball launched),
 *     or retry after FEED_TIMEOUT (ball stuck).
 *  3. CLEARING: keep feeding SHOT_CLEAR_MS so the ball clears the flywheel, then back to step 1.
 *  Releasing the trigger at any point spins the flywheel down and stops the feeder.
 * All tuning constants live in BioBuzzShooter / BioBuzzDipShooter.
 */
@TeleOp(name = "TEST: Multi Player (Dip Shooter)", group = "AndroidStudio")
public class BioBuzzMultiPlayerDipShooter extends OpMode {

    // ==========================================
    // HARDWARE MEMBERS
    // ==========================================
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotor intake = null;
    private DcMotorEx launcher = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;
    private DcMotorEx armMotor = null;

    private Follower follower = null;

    // ==========================================
    // CONSTANTS & TUNING PARAMETERS
    // ==========================================
    public static final int    ARM_UP_TICKS   = 0;    // arm must be physically up at INIT
    public static final int    ARM_DOWN_TICKS = 150;  // PLACEHOLDER, use the same value as Solo2TipAuto
    public static final double ARM_POWER      = 0.6;
    public static final double SLOW_MODE_FACTOR      = 0.7;  // Drive speed scaling in slow mode
    public static final double DEADBAND_THRESHOLD    = 0.05; // Controller stick deadband threshold
    public static final double TRIGGER_THRESHOLD     = 0.5;  // Right trigger counts as held above this
    private static final double INTAKE_EJECT_POWER   = 0.85;
    private static final int FIRED_RUMBLE_MS         = 200;  // Short pulse: shooting burst finished
    private static final int FAULT_RUMBLE_MS         = 600;  // Long buzz: flywheel slow to reach speed

    // ==========================================
    // SUBSYSTEM STATE VARIABLES
    // ==========================================
    // Drivetrain
    private double leftFrontPower;
    private double rightFrontPower;
    private double leftBackPower;
    private double rightBackPower;
    private boolean slowModeActive = false;
    private boolean lastBumperState = false;

    // Intake
    private enum IntakeState { OFF, INTAKING, EJECTING }
    private IntakeState currentIntakeState = IntakeState.OFF;
    private double intakePower = 0.0;
    private boolean lastAState = false;
    private boolean lastBState = false;

    // Launcher
    private enum LaunchState { IDLE, SPINNING_UP, FEEDING, CLEARING, STOPPING }
    private LaunchState currentLaunchState = LaunchState.IDLE;
    private double stateStartTime = 0.0;
    private int shotsFired = 0;
    private boolean spinUpFault = false;

    // ==========================================
    // OPMODE LIFECYCLE
    // ==========================================
    @Override
    public void init() {
        // Hardware Map Bindings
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
        armMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        follower = Constants.create(hardwareMap);

        // Motor Directions
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        // Zero Power Behaviors
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        // Closed-Loop Velocity Control Configuration
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        // Arm start position, intake servo directions and initial output
        moveArm(ARM_UP_TICKS);

        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);

        telemetry.addData("Status", "Initialized & Ready");
        telemetry.update();
    }

    @Override
    public void init_loop() {}

    @Override
    public void start() {}

    /**
     * Main control loop. Orchestrates each subsystem sequentially.
     */
    @Override
    public void loop() {
        handleDrivetrain();
        handleIntake();
        handleLauncher();
        applyIntakePower();
        updateTelemetry();
    }

    private void moveArm(int ticks) {
        armMotor.setTargetPosition(ticks);
        armMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        armMotor.setPower(ARM_POWER);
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

    // ==========================================
    // SUBSYSTEM 1: DRIVETRAIN
    // ==========================================
    /**
     * Reads joystick axes, filters drift, applies slow-mode scaling,
     * and calculates power for all 4 Mecanum wheels.
     */
    private void handleDrivetrain() {
        // Toggle Slow Mode on rising edge of Left Bumper
        if (gamepad1.left_bumper && !lastBumperState) {
            slowModeActive = !slowModeActive;
        }
        lastBumperState = gamepad1.left_bumper;

        double driveSpeed = slowModeActive ? SLOW_MODE_FACTOR : 1.0;

        // Clean inputs (deadband + exponential curve) and scale
        double forward = cleanInput(-gamepad1.left_stick_y) * driveSpeed;
        double strafe  = cleanInput(-gamepad1.left_stick_x)  * driveSpeed;
        double rotate  = cleanInput(gamepad1.right_stick_x) * driveSpeed;

        boolean useFieldOriented = true;
        if(useFieldOriented){

            if(gamepad1.yWasPressed()){
                follower.setHeading(0.0);
            }

            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    gamepad1.right_stick_x,
                    follower.pose().heading()
            );

            follower.manual(powers);
            follower.update();

        } else {
            follower.manual(forward, strafe, rotate);
        }
        // Uses pedro pathing method to engage motors
        follower.update();
    }

    /**
     * Cleans raw gamepad inputs:
     *  - Deadband: Discards stick drift near center (e.g. |value| < 0.05).
     *  - Exponential curve: Squares the input (value * |value|) to expand low-speed precision.
     */
    private double cleanInput(double value) {
        if (Math.abs(value) < DEADBAND_THRESHOLD) {
            return 0.0;
        }
        return value * Math.abs(value);
    }

    /**
     * Computes vector sums for Mecanum kinematics and normalizes values if clipping occurs.
     */
    private void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower  = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower   = forward - strafe + rotate;
        rightBackPower  = forward + strafe - rotate;

        // Normalize if any power exceeds 1.0 (maintains heading and trajectory)
        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower  /= max;
            rightFrontPower /= max;
            leftBackPower   /= max;
            rightBackPower  /= max;
        }

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    // ==========================================
    // SUBSYSTEM 2: INTAKE CONTROL
    // ==========================================
    /**
     * State machine for intake toggling.
     *  - 'A' button toggles between INTAKING and OFF.
     *  - 'B' button toggles between EJECTING and OFF.
     */
    private void handleIntake() {

        // Placeholder
        if (gamepad1.a) {
            moveArm(ARM_DOWN_TICKS);
        } else if (gamepad1.b) {
            moveArm(ARM_UP_TICKS);
        }
        // Placeholder

        boolean aPressed = gamepad2.a && !lastAState;
        boolean bPressed = gamepad2.b && !lastBState;
        lastAState = gamepad2.a;
        lastBState = gamepad2.b;

        if (bPressed) {
            currentIntakeState = (currentIntakeState == IntakeState.INTAKING)
                    ? IntakeState.OFF
                    : IntakeState.INTAKING;
        } else if (aPressed) {
            currentIntakeState = (currentIntakeState == IntakeState.EJECTING)
                    ? IntakeState.OFF
                    : IntakeState.EJECTING;
        }

        // Translate state to baseline power
        switch (currentIntakeState) {
            case INTAKING:
                intakePower = INTAKE_EJECT_POWER;
                break;
            case EJECTING:
                intakePower = -INTAKE_EJECT_POWER;
                break;
            case OFF:
            default:
                intakePower = 0.0;
                break;
        }
    }

    /**
     * Clamps and applies final intake power to hardware.
     * Runs after handleLauncher() so the shooting feed can override intakePower safely.
     */
    private void applyIntakePower() {
        double clampedPower = Math.max(-1.0, Math.min(1.0, intakePower));
        intake.setPower(clampedPower);
        leftIntakeServo.setPower(clampedPower);
        rightIntakeServo.setPower(clampedPower);
    }

    // ==========================================
    // SUBSYSTEM 3: DIP-BASED LAUNCHER (hold Right Trigger)
    // ==========================================
    /**
     * Non-blocking dip shooter. Fires ball after ball while Right Trigger is held.
     *  1. IDLE: waits for the trigger.
     *  2. SPINNING_UP: waits for the flywheel to reach target speed.
     *  3. FEEDING: feeds until the flywheel speed dips (ball launched) or FEED_TIMEOUT (retry).
     *  4. CLEARING: keeps feeding SHOT_CLEAR_MS so the ball clears, then back to SPINNING_UP.
     *  5. STOPPING: shuts off launcher and feeder, resets to IDLE (entered when the trigger is released).
     */
    private void handleLauncher() {
        boolean held = gamepad2.right_trigger > TRIGGER_THRESHOLD;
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
                    launcher.setVelocity(0);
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
                    // Keep waiting (the operator decides when to release), but let them know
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
                    // Ball stuck: stop feeding and retry from spin-up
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
                launcher.setVelocity(0);
                if (shotsFired > 0) {
                    rumbleBoth(FIRED_RUMBLE_MS);
                }
                currentLaunchState = LaunchState.IDLE;
                break;
        }

        // Feed output: only while a ball is being fed. Overrides the manual intake toggle.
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

    /**
     * Rumbles both controllers so driver and operator get the same launcher feedback.
     */
    private void rumbleBoth(int durationMs) {
        gamepad1.rumble(durationMs);
        gamepad2.rumble(durationMs);
    }

    // ==========================================
    // SUBSYSTEM 4: TELEMETRY DIAGNOSTICS
    // ==========================================
    /**
     * Publishes real-time driver feedback and hardware states to the Driver Station.
     */
    private void updateTelemetry() {
        telemetry.addData("⚡ DRIVE MODE", slowModeActive ? "⚠️ SLOW MODE (30%)" : "🏎️ NORMAL (100%)");
        telemetry.addData("📥 INTAKE", currentIntakeState);

        String statusText;
        switch (currentLaunchState) {
            case SPINNING_UP:
                statusText = spinUpFault ? "🚨 SLOW TO REACH SPEED (release to cancel)" : "🔄 SPINNING UP (Wait...)";
                break;
            case FEEDING:
            case CLEARING:
                statusText = "🔥 FIRING!";
                break;
            case STOPPING:
            case IDLE:
            default:
                statusText = "💤 IDLE (Hold Right Trigger to shoot)";
                break;
        }
        telemetry.addData("🚀 LAUNCHER", statusText);
        telemetry.addData("Flywheel", "%.0f / %d ticks/s", launcher.getVelocity(),
                BioBuzzShooter.LAUNCHER_TARGET_VELOCITY);
        telemetry.addData("Shots this hold", shotsFired);

        // Flushes data to the Driver Station display every cycle
        telemetry.update();
    }
}