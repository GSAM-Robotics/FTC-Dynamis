package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;

public class Odometry {

    private double yawOffset;
    private long deadline = Long.MAX_VALUE;
    private boolean completedMotion;
    private static final double HEADING_KP = 0, HEADING_KI = 0, HEADING_KD = 0;
    private final PIDController headingPID = new PIDController(HEADING_KP, HEADING_KI, HEADING_KD);

    public void setDeadline(long absoluteNanoTime) { deadline = absoluteNanoTime; }
    public static boolean needsCalibration() {
        return (TURN_KP == 0 && TURN_KI == 0 && TURN_KD == 0) ||
                (DRIVE_KP == 0 && DRIVE_KI == 0 && DRIVE_KD == 0);
    }
    public boolean succeeded() { return completedMotion; }

    public void setPose(double px, double py, double degrees) {
        x = px;
        y = py;
        theta = Math.toRadians(degrees);
        yawOffset = theta - getImuTheta();
        lastTheta = theta;
        lastLeftTicks = leftMotor.getCurrentPosition();
        lastRightTicks = rightMotor.getCurrentPosition();
        accumulatedAngle = 0;
        headingPID.reset();
        turnPID.reset();
        drivePID.reset();
    }

    private double x = 0.0;
    private double y = 0.0;
    private double theta = 0.0;
    private double accumulatedAngle = 0.0;

    private final DcMotor leftMotor;
    private final DcMotor rightMotor;
    private final IMU imu;
    private final Drivetrain drivetrain;
    private final LinearOpMode opMode;

    private final double wheelRadius;
    private final double ticksPerRevolution;

    private Integer lastLeftTicks = null;
    private Integer lastRightTicks = null;
    private double lastTheta = 0.0;

    private static final double TURN_KP = 1, TURN_KI = 0, TURN_KD = 0;
    private final PIDController turnPID = new PIDController(TURN_KP, TURN_KI, TURN_KD);

    private static final double DRIVE_KP = 0, DRIVE_KI = 0, DRIVE_KD = 0;
    private final PIDController drivePID = new PIDController(DRIVE_KP, DRIVE_KI, DRIVE_KD);

    private static final double MAX_TURN_POWER = 0.40;
    private static final double MAX_DRIVE_POWER = 0.35;

    private static final double ANGLE_TOLERANCE = 1.0;
    private static final double DISTANCE_TOLERANCE = 0.01;

    private static final double TURN_TIMEOUT = 4.0;
    private static final double DRIVE_TIMEOUT = 5.0;

    private static final double SETTLE_TIME = 0.2;

    public Odometry(
            DcMotor leftMotor,
            DcMotor rightMotor,
            IMU imu,
            Drivetrain drivetrain,
            LinearOpMode opMode,
            double wheelRadius,
            double ticksPerRevolution
    ) {
        this.leftMotor = leftMotor;
        this.rightMotor = rightMotor;
        this.imu = imu;
        this.drivetrain = drivetrain;
        this.opMode = opMode;
        this.wheelRadius = wheelRadius;
        this.ticksPerRevolution = ticksPerRevolution;
    }

    private double getImuTheta() {
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        return orientation.getYaw(AngleUnit.RADIANS);
    }

    public void update() {
        int leftTicks = leftMotor.getCurrentPosition();
        int rightTicks = rightMotor.getCurrentPosition();
        double currentTheta = getImuTheta() + yawOffset;

        if (lastLeftTicks == null || lastRightTicks == null) {
            lastLeftTicks = leftTicks;
            lastRightTicks = rightTicks;
            theta = currentTheta;
            lastTheta = currentTheta;
            return;
        }

        int deltaLeftTicks = leftTicks - lastLeftTicks;
        int deltaRightTicks = rightTicks - lastRightTicks;

        double leftTurns = deltaLeftTicks / ticksPerRevolution;
        double rightTurns = deltaRightTicks / ticksPerRevolution;

        double dLeft = leftTurns * 2.0 * Math.PI * wheelRadius;
        double dRight = rightTurns * 2.0 * Math.PI * wheelRadius;
        double distance = (dLeft + dRight) / 2.0;

        double deltaTheta = angleDifferenceRad(currentTheta, lastTheta);
        accumulatedAngle += deltaTheta;

        double thetaMid = lastTheta + deltaTheta / 2.0;

        x += distance * Math.cos(thetaMid);
        y += distance * Math.sin(thetaMid);

        theta = currentTheta;

        lastLeftTicks = leftTicks;
        lastRightTicks = rightTicks;
        lastTheta = currentTheta;
    }

    public double angleDifferenceRad(double currentAngle, double startAngle) {
        double difference = currentAngle - startAngle;

        while (difference > Math.PI) {
            difference -= 2.0 * Math.PI;
        }

        while (difference < -Math.PI) {
            difference += 2.0 * Math.PI;
        }

        return difference;
    }

    public void turnLeft(double targetAngleDeg) {
        turn(targetAngleDeg);
    }

    public void turnRight(double targetAngleDeg) {
        turn(-targetAngleDeg);
    }

    private void turn(double targetAngleDeg) {
        update();

        accumulatedAngle = 0.0;
        turnPID.reset();

        long startTime = System.nanoTime();

        double settledSince = -1.0;
        boolean completed = false;

        try {
            while (opMode.opModeIsActive() && System.nanoTime() < deadline) {
                update();

                double elapsed = (System.nanoTime() - startTime) / 1e9;

                if (elapsed >= TURN_TIMEOUT) break;

                double currentAngle = Math.toDegrees(accumulatedAngle);
                double error = targetAngleDeg - currentAngle;

                double power = turnPID.calculate(targetAngleDeg, currentAngle);

                power = Math.max(-MAX_TURN_POWER,
                        Math.min(MAX_TURN_POWER, power));

                if (Math.abs(error) <= ANGLE_TOLERANCE) {
                    power = 0.0;

                    if (settledSince < 0.0) {
                        settledSince = elapsed;
                    }

                    if (elapsed - settledSince >= SETTLE_TIME) {
                        completed = true;
                        break;
                    }
                } else {
                    settledSince = -1.0;
                }

                drivetrain.setPower(-power, power);

                opMode.telemetry.addData("Target Angle", "%.2f", targetAngleDeg);
                opMode.telemetry.addData("Current Angle", "%.2f", currentAngle);
                opMode.telemetry.addData("Angular Error", "%.2f", error);
                opMode.telemetry.addData("IMU Yaw", "%.2f", Math.toDegrees(theta));
                opMode.telemetry.addData("Pose / motion", "%.3f %.3f %.1f running", x, y, Math.toDegrees(theta));
                opMode.telemetry.addData("PID Power", "%.4f", power);
                opMode.telemetry.addData("Elapsed Time", "%.2f", elapsed);
                opMode.telemetry.update();

                opMode.sleep(10);
            }
        } finally {
            drivetrain.stop();
            completedMotion = completed;
        }

        update();

        double finalAngle = Math.toDegrees(accumulatedAngle);

        opMode.telemetry.addData("Target Angle", "%.2f", targetAngleDeg);
        opMode.telemetry.addData("Final Angle", "%.2f", finalAngle);
        opMode.telemetry.addData("Final Error", "%.2f", targetAngleDeg - finalAngle);
        opMode.telemetry.addData("Turn Status",
                completed ? "Completed" : "Interrupted");
        opMode.telemetry.update();
    }

    public void driveDistance(double targetDistance) {
        update();

        drivePID.reset();
        headingPID.reset();

        double startX = x;
        double startY = y;
        double startTheta = theta;

        long startTime = System.nanoTime();

        double settledSince = -1.0;
        boolean completed = false;

        try {
            while (opMode.opModeIsActive() && System.nanoTime() < deadline) {
                update();

                double elapsed = (System.nanoTime() - startTime) / 1e9;

                if (elapsed >= DRIVE_TIMEOUT) break;

                double deltaX = x - startX;
                double deltaY = y - startY;

                double travelledDistance =
                        deltaX * Math.cos(startTheta)
                                + deltaY * Math.sin(startTheta);

                double error = targetDistance - travelledDistance;

                double power = drivePID.calculate(targetDistance, travelledDistance);

                power = Math.max(-MAX_DRIVE_POWER,
                        Math.min(MAX_DRIVE_POWER, power));

                if (Math.abs(error) <= DISTANCE_TOLERANCE) {
                    power = 0.0;

                    if (settledSince < 0.0) {
                        settledSince = elapsed;
                    }

                    if (elapsed - settledSince >= SETTLE_TIME) {
                        completed = true;
                        break;
                    }
                } else {
                    settledSince = -1.0;
                }

                double drift = Math.toDegrees(angleDifferenceRad(startTheta, theta));
                double trim = power == 0 ? 0 : Math.max(-0.12, Math.min(0.12, headingPID.calculate(drift, 0)));
                drivetrain.setPower(power - trim, power + trim);

                opMode.telemetry.addData("Target Distance", "%.3f", targetDistance);
                opMode.telemetry.addData("Current Distance", "%.3f", travelledDistance);
                opMode.telemetry.addData("Distance Error", "%.3f", error);
                opMode.telemetry.addData("IMU Yaw", "%.2f", Math.toDegrees(theta));
                opMode.telemetry.addData("Pose / motion", "%.3f %.3f %.1f running", x, y, Math.toDegrees(theta));
                opMode.telemetry.addData("PID Power", "%.4f", power);
                opMode.telemetry.addData("Elapsed Time", "%.2f", elapsed);
                opMode.telemetry.update();

                opMode.sleep(10);
            }
        } finally {
            drivetrain.stop();
            completedMotion = completed;
        }

        update();

        double finalDistance =
                (x - startX) * Math.cos(startTheta)
                        + (y - startY) * Math.sin(startTheta);

        opMode.telemetry.addData("Target Distance", "%.3f", targetDistance);
        opMode.telemetry.addData("Final Distance", "%.3f", finalDistance);
        opMode.telemetry.addData("Final Error", "%.3f", targetDistance - finalDistance);
        opMode.telemetry.addData("Drive Status",
                completed ? "Completed" : "Interrupted");
        opMode.telemetry.update();
    }

    public void reset() {
        x = 0.0;
        y = 0.0;
        theta = 0.0;
        accumulatedAngle = 0.0;

        turnPID.reset();
        drivePID.reset();

        yawOffset = 0;
        imu.resetYaw();

        lastTheta = 0.0;
        lastLeftTicks = null;
        lastRightTicks = null;
    }

    public static class Pose {
        public final double x;
        public final double y;
        public final double thetaRad;
        public final double thetaDeg;

        public Pose(double x, double y, double theta) {
            this.x = x;
            this.y = y;
            this.thetaRad = theta;
            this.thetaDeg = Math.toDegrees(theta);
        }
    }

    public Pose getPose() {
        return new Pose(x, y, theta);
    }
}