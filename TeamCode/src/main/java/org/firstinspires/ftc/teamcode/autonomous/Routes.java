package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.control.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.vision.processors.AprilTagDetector;

public class Routes {

    private final LinearOpMode opMode;
    private final Odometry odometry;
    private final Drivetrain drivetrain;
    private final Shooter shooter;
    private final AprilTagDetector aprilTags;
    private final AutonomousConfig config;

    private static final double ROBOT_WIDTH = 0.44;
    private static final double ROBOT_LENGTH = 0.44;

    private static final double DETECT_TIMEOUT_S = 2.0;
    private static final double SEARCH_POWER = 0.20;
    private static final double SEARCH_TIMEOUT_S = 3.0;

    private static final double TURN_GAIN = 0.015;
    private static final double MAX_TURN = 0.30;
    private static final double MIN_TURN = 0.12;
    private static final double ALIGN_TOLERANCE_DEG = 2.0;
    private static final double ALIGN_STABLE_S = 0.25;
    private static final double ALIGN_TIMEOUT_S = 3.0;
    private static final double LOST_TAG_TIMEOUT_S = 0.5;

    private static final int SHOTS = 1;
    private static final double SHOT_TIMEOUT_S = 6.0;

    private AprilTagDetector.Target target = null;

    public Routes(LinearOpMode opMode, Odometry odometry, Drivetrain drivetrain,
                  Shooter shooter, AprilTagDetector aprilTags, AutonomousConfig config) {
        this.opMode = opMode;
        this.odometry = odometry;
        this.drivetrain = drivetrain;
        this.shooter = shooter;
        this.aprilTags = aprilTags;
        this.config = config;
    }

    public void execute() {
        if (config.getRoute() == 1) {
            route1();
        } else {
            route2();
        }
    }

    private void turn(double angle) {
        if (config.isBlue()) angle = -angle;

        if (angle > 0) {
            odometry.turnLeft(angle);
        } else if (angle < 0) {
            odometry.turnRight(-angle);
        }
    }

    private void route1() {
        boolean found = detectTag();

        if (found && alignToTag()) {
            shoot(SHOTS);
        } else {
            status("Tag not found: skipping shooter phase");
        }

        park();
    }

    private void route2() {

    }

    private boolean detectTag() {
        ElapsedTime timer = new ElapsedTime();

        while (opMode.opModeIsActive() && timer.seconds() < DETECT_TIMEOUT_S) {
            target = aprilTags.getAllianceTarget(config.isBlue());
            if (target != null) return true;
            status("Looking for tag (stopped)");
        }

        double dir = config.isBlue() ? -1 : 1;
        timer.reset();
        while (opMode.opModeIsActive() && timer.seconds() < SEARCH_TIMEOUT_S) {
            target = aprilTags.getAllianceTarget(config.isBlue());
            if (target != null) {
                drivetrain.stop();
                return true;
            }
            drivetrain.setPower(-SEARCH_POWER * dir, SEARCH_POWER * dir);
            status("Looking for tag (spinning)");
        }

        drivetrain.stop();
        return false;
    }

    private boolean alignToTag() {
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime stable = new ElapsedTime();
        ElapsedTime sinceSeen = new ElapsedTime();

        while (opMode.opModeIsActive() && timer.seconds() < ALIGN_TIMEOUT_S) {
            AprilTagDetector.Target t = aprilTags.getAllianceTarget(config.isBlue());

            if (t == null) {
                drivetrain.stop();
                if (sinceSeen.seconds() > LOST_TAG_TIMEOUT_S) return false;
                continue;
            }
            sinceSeen.reset();
            target = t;

            double error = t.bearing;

            if (Math.abs(error) <= ALIGN_TOLERANCE_DEG) {
                drivetrain.stop();
                if (stable.seconds() >= ALIGN_STABLE_S) return true;
            } else {
                stable.reset();
                double power = Range.clip(Math.abs(error) * TURN_GAIN, MIN_TURN, MAX_TURN);
                power *= Math.signum(error);
                drivetrain.setPower(-power, power);
            }

            opMode.telemetry.addData("Target", t.name);
            opMode.telemetry.addData("Bearing", "%.1f degrees", t.bearing);
            opMode.telemetry.addData("Distance", "%.1f pol", t.range);
            opMode.telemetry.update();
        }

        drivetrain.stop();
        return false;
    }

    private void shoot(int shots) {
        for (int i = 0; i < shots && opMode.opModeIsActive(); i++) {
            shooter.launch();
            ElapsedTime timer = new ElapsedTime();

            while (opMode.opModeIsActive() && shooter.isBusy() && timer.seconds() < SHOT_TIMEOUT_S) {
                shooter.update();
                status("Shooting " + (i + 1) + "/" + shots);
            }
            shooter.stop();
        }
    }

    private void park() {
        // TODO: rota de estacionamento.
    }

    private void status(String msg) {
        opMode.telemetry.addData("Status", msg);
        opMode.telemetry.addData("Looking", aprilTags.getVisibleNames());
        opMode.telemetry.update();
    }
}