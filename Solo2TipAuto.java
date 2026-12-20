package org.firstinspires.ftc.teamcode.autos
;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Solo2TipAuto", group = "Autonomous")
public class Solo2TipAuto extends LinearOpMode {

    // Tuning
    private static final int    ARM_UP_TICKS   = 0;    // arm must be physically up at INIT
    private static final int    ARM_DOWN_TICKS = 150;  // PLACEHOLDER, tune this
    private static final double ARM_POWER      = 0.6;

    private static final double INTAKE_POWER   = 0.85;
    private static final double FEED_POWER     = 1.0;
    private static final int    LAUNCH_VELOCITY     = 1250;
    private static final int    LAUNCH_MIN_VELOCITY = 1200; // start feeding above this

    private static final long SHOOT_MS  = 4500;  // each shooting stop
    private static final long POLLEN_MS = 3000;  // wait at the pollen with intake running

    // ---------- Hardware ----------
    private Follower follower;
    private DcMotor intake;
    private DcMotorEx launcher, armMotor;
    private CRServo leftIntakeServo, rightIntakeServo, windmillServo;

    private boolean shooting = false;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56.2532, 7.7468, 90);
    private final Pose start_2 = poseFactory.of(56.2532, 7.7468, 90);
    private final Pose gottoPollenStart = poseFactory.of(56.2532, 7.7468, 90);
    private final Pose gottoPollen = poseFactory.of(19.7499, 45.89, 0);
    private final Pose grabPollenStart = poseFactory.of(19.7499, 45.89, 0);
    private final Pose grabPollen = poseFactory.of(14.0389, 45.89, 0);
    private final Pose backupStart = poseFactory.of(14.0389, 45.89, 0);
    private final Pose backup = poseFactory.of(19.75, 45.89, 0);
    private final Pose positionShootStart = poseFactory.of(19.75, 45.89, 0);
    private final Pose positionShoot = poseFactory.of(47.5564, 122.9886, 285);
    private final Pose positionShootControl1 = poseFactory.of(26.4039, 99.8434, 0);
    private final Pose morePollenStart = poseFactory.of(47.5564, 122.9886, 285);
    private final Pose morePollen = poseFactory.of(46.739, 125.0508, 270);
    private final Pose grab2ndPollenStart = poseFactory.of(46.739, 125.0508, 270);
    private final Pose grab2ndPollen = poseFactory.of(46.8214, 129.1287, 270);
    private final Pose aimStart = poseFactory.of(46.8214, 129.1287, 270);
    private final Pose aim = poseFactory.of(46.8732, 123.1122, 285);
    private final Pose shoot = poseFactory.of(46.87, 123.11, 285);
    private final Pose moveStart = poseFactory.of(46.87, 123.11, 270);
    private final Pose move = poseFactory.of(4.6172, 98.0248, 90);
    private final Pose moveControl1 = poseFactory.of(30.5888, 85.202, 0);

    // Robot doing its job?
    private void armDown() { moveArm(ARM_DOWN_TICKS); }
    private void armUp()   { moveArm(ARM_UP_TICKS); }

    private void moveArm(int ticks) {
        armMotor.setTargetPosition(ticks);
        armMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        armMotor.setPower(ARM_POWER);
    }

    private void intakeOn() {
        intake.setPower(INTAKE_POWER);
        leftIntakeServo.setPower(INTAKE_POWER);
        rightIntakeServo.setPower(INTAKE_POWER);
    }

    private void intakeOff() {
        intake.setPower(0);
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
    }

    private void flywheelOn() {
        launcher.setVelocity(LAUNCH_VELOCITY);
    }

    private void shooterOff() {
        launcher.setVelocity(0);
        windmillServo.setPower(0);
        intakeOff();
    }

    // Runs every loop: while "shooting", feed only once the flywheel is up to speed
    private void shooterUpdate() {
        if (!shooting) return;
        flywheelOn();
        if (launcher.getVelocity() >= LAUNCH_MIN_VELOCITY) {
            windmillServo.setPower(FEED_POWER);
            intake.setPower(-FEED_POWER);
            leftIntakeServo.setPower(-FEED_POWER);
            rightIntakeServo.setPower(-FEED_POWER);
        }
    }

    // Shoot for SHOOT_MS, then shut the shooter off
    private Command shootFor() {
        return sequential(
                instant(() -> shooting = true),
                waitMs(SHOOT_MS),
                instant(() -> { shooting = false; shooterOff(); })
        );
    }

    // Auto Routine!!
    public Command autoRoutine() {
        return sequential(
                shootFor(),                                   // 1. shoot from start

                instant(this::armDown),                       // 2. arm down while driving to flower
                follow(follower, gottoPollen()),
                instant(this::intakeOn),                      // 3. creep forward, intake running
                follow(follower, grabPollen()),
                waitMs(POLLEN_MS),

                instant(this::intakeOff),                     // 4. back out, arm up, intake off
                instant(this::armUp),
                follow(follower, backup()),

                instant(this::flywheelOn),                    // 5. curve to other side, spin up
                follow(follower, positionShoot()),
                shootFor(),                                   //    shoot

                instant(this::armDown),                       // 6. turn around, get pollen
                follow(follower, morePollen()),
                instant(this::intakeOn),
                follow(follower, grab2ndPollen()),
                waitMs(POLLEN_MS),

                instant(this::intakeOff),                     // 7. turn again, shoot
                instant(this::armUp),
                instant(this::flywheelOn),
                follow(follower, aim()),
                shootFor(),

                follow(follower, move())                      // 8. park
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        intake           = hardwareMap.get(DcMotor.class, "intake");
        launcher         = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo    = hardwareMap.get(CRServo.class, "windmill_servo");
        leftIntakeServo  = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");
        armMotor         = hardwareMap.get(DcMotorEx.class, "arm_motor");

        armMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        armMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(40, 0, 0, 12.5));

        armUp();
        shooterOff();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            shooterUpdate();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("Flywheel", launcher.getVelocity());
            telemetry.addData("Arm ticks", armMotor.getCurrentPosition());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        shooterOff();
    }

    /*public Path start() {
        return Paths.line(start, start_2).linear(start, start_2);
    }*/
    public Path gottoPollen() {
        return Paths.line(gottoPollenStart, gottoPollen).linear(gottoPollenStart, gottoPollen);
    }

    public Path grabPollen() {
        return Paths.line(grabPollenStart, grabPollen).linear(grabPollenStart, grabPollen);
    }

    public Path backup() {
        return Paths.line(backupStart, backup).linear(backupStart, backup);
    }

    public Path positionShoot() {
        return Paths.curve(positionShootStart, positionShootControl1, positionShoot).linear(positionShootStart, positionShoot);
    }

    public Path morePollen() {
        return Paths.line(morePollenStart, morePollen).linear(morePollenStart, morePollen);
    }

    public Path grab2ndPollen() {
        return Paths.line(grab2ndPollenStart, grab2ndPollen).linear(grab2ndPollenStart, grab2ndPollen);
    }

    public Path aim() {
        return Paths.line(aimStart, aim).linear(aimStart, aim);
    }

    public Path shoot() {
        return Paths.line(aim, shoot).constant(shoot);
    }

    public Path move() {
        return Paths.curve(moveStart, moveControl1, move).linear(moveStart, move);
    }
}