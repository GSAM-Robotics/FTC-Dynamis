package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.control.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.vision.processors.AprilTagDetector;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import static org.firstinspires.ftc.teamcode.autonomous.AutonomousConfig.Strategy.*;

public class Routes {
    static final double HALF_FIELD = 1.8288, HALF_ROBOT = 0.22;
    static final double TILE = 0.6096;
    static final double BAY_X = 1.32, ENTRY_X = 1.12;
    static final double WALL = HALF_FIELD - HALF_ROBOT;
    static final double CELL_X = 0.4004, CELL_Y = -0.324;
    static final double LANE_Y = -1.00, PARK_Y = -1.48;
    static final double NEAR_SLOT = -0.58, FAR_SLOT = -1.16;
    // Wall clearance is measured from the nearest corner of the oriented chassis.
    private static final double FIRST_WALL_GAP = (WALL - 1.46) / 2;
    private static final double SECOND_WALL_GAP = (HALF_FIELD - 1.27
            - HALF_ROBOT * (Math.cos(Math.toRadians(4)) + Math.sin(Math.toRadians(4)))) / 2;
    private static final double SECOND_STAGE_X = -1.19;
    static final double FLOWER_START_OFFSET = 0.055;
    static final double SECOND_ROUTE_TWO_START_X = 0.135;
    static final double SECOND_AIM_OFFSET_DEG = 14.0;
    private static final double SHOT_POSITION_TOLERANCE = 0.025;
    // Camera origin in robot forward/left/up axes, metres. Upright camera.
    private static final double CAMERA_FORWARD = -0.22, CAMERA_LEFT = 0;
    private static final double CAMERA_PITCH = 0, CAMERA_YAW = 180, SHOOTER_YAW = 180;
    private static final double SHOT_HEADING_TOLERANCE = 2.5;
    private static final double MAX_VISION_CORRECTION = 1.5;
    private static final long VISION_SAMPLE_NS = 200_000_000L;
    private static final long VISION_TURN_NS = 450_000_000L;
    private static final double MATCH_SECONDS = 29.5, PARK_RESERVE = 11;
    private static final double CYCLE_SECONDS = 6.1;

    private final LinearOpMode op;
    private final Odometry odometry;
    private final Shooter shooter;
    private final AprilTagDetector tags;
    private final AutonomousConfig config;
    private final int alliance;
    private long end, scoreEnd;

    public Routes(LinearOpMode op, Odometry odometry, Drivetrain drive, Shooter shooter,
                  AprilTagDetector tags, AutonomousConfig config) {
        this.op = op;
        this.odometry = odometry;
        this.shooter = shooter;
        this.tags = tags;
        this.config = config;
        alliance = config.isBlue() ? -1 : 1;
    }

    static double[] start(AutonomousConfig c) {
        boolean one = c.getRoute() == 1;
        double[] s;
        switch (c.strategy()) {
            case SCORE_FIRST: s = one ? new double[]{WALL,-0.5*TILE,180} : new double[]{2*TILE-HALF_ROBOT+FLOWER_START_OFFSET,-WALL,90}; break;
            case SCORE_SECOND: s = one ? new double[]{-WALL,-2*TILE+HALF_ROBOT-FLOWER_START_OFFSET,0} : new double[]{SECOND_ROUTE_TWO_START_X,-WALL,90}; break;
            case PARK_ONLY: s = one ? new double[]{-0.5*TILE,-WALL,90} : new double[]{-WALL,-2.5*TILE,0}; break;
            default: throw new IllegalArgumentException("TEST has no field pose");
        }
        if (c.isBlue()) {
            s[0] *= -1;
            s[1] *= -1;
            s[2] = (s[2] + 180) % 360;
        }
        return s;
    }

    public void execute(long matchStart) {
        end = matchStart + (long)(MATCH_SECONDS * 1e9);
        scoreEnd = end - (long)(PARK_RESERVE * 1e9);
        odometry.setDeadline(end);
        if (config.strategy() == TEST) { test(); return; }
        double[] s = start(config);
        odometry.setPose(s[0],s[1],s[2]);
        boolean one = config.getRoute() == 1;
        if (config.strategy() == PARK_ONLY) {
            odometry.driveDistance(one ? WALL + PARK_Y : WALL + FAR_SLOT);
            if (one && odometry.succeeded()) go(NEAR_SLOT, PARK_Y);
            return;
        }

        boolean first = config.strategy() == SCORE_FIRST;
        int side = first ? 1 : -1;
        // Clear the wall before any turn. Route 2 joins the outside lane.
        odometry.driveDistance(one ? WALL - BAY_X : WALL + LANE_Y);
        if (!odometry.succeeded()) return;
        // Only SECOND 2 crosses the field. Stay in the lane until past the HIVE.
        if (!one && !first && !go(-ENTRY_X, LANE_Y)) return;
        double aimOffset = Math.toRadians(first ? 0 : SECOND_AIM_OFFSET_DEG);
        double shotHeading = first ? 0 : 180 - SECOND_AIM_OFFSET_DEG;
        double heading = Math.toRadians(shotHeading);
        double forwardX = Math.cos(heading), forwardY = Math.sin(heading);
        double chassisReach = HALF_ROBOT * (Math.cos(aimOffset) + Math.sin(aimOffset));
        double shotX = side * (HALF_FIELD - chassisReach - (first ? FIRST_WALL_GAP : SECOND_WALL_GAP));
        double cellX = side * CELL_X;
        double shotY = CELL_Y + (cellX - shotX) * Math.tan(aimOffset);
        double approachX = first ? BAY_X : SECOND_STAGE_X;
        double approachY = shotY - (shotX - approachX) * forwardY / forwardX;
        long shotDeadline = scoreEnd - (long)(CYCLE_SECONDS * 1e9);
        odometry.setDeadline(shotDeadline);
        double approachHeading = shotHeading + (alliance < 0 ? 180 : 0);
        boolean approachedWall = false;
        if (go(approachX, approachY) && turnTo(approachHeading) && active(shotDeadline)) {
            Odometry.Pose pose = odometry.getPose();
            double dx = shotX - alliance * pose.x, dy = shotY - alliance * pose.y;
            double travel = dx * forwardX + dy * forwardY;
            double crossTrack = dy * forwardX - dx * forwardY;
            if (travel > 0 && Math.abs(crossTrack) <= SHOT_POSITION_TOLERANCE) {
                approachedWall = true;
                odometry.driveDistance(travel);
                odometry.update();
                if (odometry.succeeded() && shotPoseValid(shotX, shotY, cellX) && active(shotDeadline)) {
                    assistAim(first, aimHeading(cellX), shotDeadline - VISION_TURN_NS);
                    odometry.update();
                    if (shotPoseValid(shotX, shotY, cellX) && active(shotDeadline)) launch();
                }
            }
        }
        odometry.setDeadline(end);
        if (approachedWall) {
            // Reverse out of the wall corridor before any full turn.
            Odometry.Pose pose = odometry.getPose();
            double retreat = (alliance * pose.x - approachX) * forwardX
                    + (alliance * pose.y - approachY) * forwardY;
            if (retreat > 0.01) {
                odometry.driveDistance(-retreat);
                if (!odometry.succeeded()) return;
            }
        }
        park(first);
    }

    private boolean shotPoseValid(double shotX, double shotY, double cellX) {
        Odometry.Pose pose = odometry.getPose();
        return Math.hypot(pose.x - alliance * shotX, pose.y - alliance * shotY)
                <= SHOT_POSITION_TOLERANCE
                && Math.abs(Math.IEEEremainder(pose.thetaDeg - aimHeading(cellX), 360))
                <= SHOT_HEADING_TOLERANCE;
    }

    private double aimHeading(double redCellX) {
        Odometry.Pose pose = odometry.getPose();
        return Math.toDegrees(Math.atan2(pose.y - alliance * CELL_Y, pose.x - alliance * redCellX))
                + 180 - SHOOTER_YAW;
    }

    private void launch() {
        shooter.launch();
        long stop = Math.min(scoreEnd, System.nanoTime() + (long)(CYCLE_SECONDS * 1e9));
        while (active(stop) && shooter.isBusy()) {
            shooter.update();
            shooter.addTelemetry(op.telemetry);
            op.telemetry.update();
            op.idle();
        }
        shooter.stop();
        shooter.addTelemetry(op.telemetry);
        op.telemetry.update();
    }

    private void test() { odometry.turnRight(90); }

    private boolean active(long limit) { return op.opModeIsActive() && System.nanoTime() < limit; }

    private boolean turnTo(double globalDegrees) {
        double delta = Math.IEEEremainder(globalDegrees - odometry.getPose().thetaDeg, 360);
        if (Math.abs(delta) <= 1) return true;
        if (delta > 0) odometry.turnLeft(delta); else odometry.turnRight(-delta);
        return odometry.succeeded();
    }

    // RED-frame conservative footprints (m), reflected by half a turn for BLUE.
    private static final double[][] OBSTACLES = {
        {-0.66, 0.66, -0.64, 0.64}, {1.64, 1.83, -1.83, -1.19},
        {0.50, 0.69, -1.83, -1.65}, {-1.83, -1.65, -0.69, -0.50}
    };

    private boolean clearance(double x, double y, double radius) {
        if (Math.max(Math.abs(x), Math.abs(y)) + radius >= HALF_FIELD) return false;
        for (int sign : new int[]{1,-1}) {
            for (double[] box : OBSTACLES) {
                double dx = Math.max(0, Math.max(box[0]-sign*x, sign*x-box[1]));
                double dy = Math.max(0, Math.max(box[2]-sign*y, sign*y-box[3]));
                if (Math.hypot(dx,dy) <= radius) return false;
            }
        }
        return true;
    }

    private boolean go(double redX, double redY) {
        odometry.update();
        Odometry.Pose pose = odometry.getPose();
        double dx = alliance * redX - pose.x, dy = alliance * redY - pose.y;
        double distance = Math.hypot(dx,dy);
        if (distance <= 0.015) return true;
        int steps = (int)Math.ceil(distance / 0.01);
        // Inflate the circumscribed disk by half the sample spacing.
        double radius = Math.sqrt(2)*HALF_ROBOT + 0.005;
        for (int i = 0; i <= steps; i++) {
            double t = (double)i / steps;
            if (!clearance(alliance*(pose.x+t*dx), alliance*(pose.y+t*dy),radius)) return false;
        }
        if (!turnTo(Math.toDegrees(Math.atan2(dy,dx)))) return false;
        odometry.driveDistance(distance);
        odometry.update();
        return odometry.succeeded() && Math.hypot(alliance*redX-odometry.getPose().x,
                alliance*redY-odometry.getPose().y) <= 0.04;
    }

    private void park(boolean first) {
        odometry.update();
        Odometry.Pose pose = odometry.getPose();
        double x = alliance*pose.x, y = alliance*pose.y;
        // Exit the shooting bay on its own side before crossing behind the HIVE.
        if (Math.abs(x) > 1.48 || y > 0 || y < -1.48 ||
                (y > LANE_Y + 0.05 && Math.abs(x) < 0.94)) return;
        if (!go(x, LANE_Y)) return;
        double slot = first ? NEAR_SLOT : FAR_SLOT;
        if (go(slot, LANE_Y)) go(slot, PARK_Y);
    }

    private void assistAim(boolean first, double nominalHeading, long assistDeadline) {
        if (tags == null || !active(assistDeadline)) return;
        String name = (config.isBlue() ? "BLUE " : "RED ") +
                ((first != config.isBlue()) ? "AUDIENCE" : "SCORING");
        long sampleDeadline = Math.min(assistDeadline, System.nanoTime() + VISION_SAMPLE_NS);
        long lastFrame = 0;
        double previousHeadingCorrection = Double.NaN;
        while (active(sampleDeadline)) {
            AprilTagClusterDetection detection;
            try {
                detection = tags.scorable(name);
            } catch (RuntimeException cameraUnavailable) {
                return;
            }
            if (detection != null && detection.frameAcquisitionNanoTime != lastFrame) {
                lastFrame = detection.frameAcquisitionNanoTime;
                double pitch = Math.toRadians(CAMERA_PITCH), yaw = Math.toRadians(CAMERA_YAW);
                double cameraForward = 0.0254 * (detection.ftcPose.y * Math.cos(pitch)
                        - detection.ftcPose.z * Math.sin(pitch));
                double cameraLeft = -0.0254 * detection.ftcPose.x;
                double forward = CAMERA_FORWARD + cameraForward * Math.cos(yaw) - cameraLeft * Math.sin(yaw);
                double left = CAMERA_LEFT + cameraForward * Math.sin(yaw) + cameraLeft * Math.cos(yaw);
                double correction = Math.IEEEremainder(odometry.getPose().thetaDeg - nominalHeading
                        + Math.toDegrees(Math.atan2(left, forward)) - SHOOTER_YAW, 360);
                if (!(cameraForward > 0) || !(Math.abs(correction) <= MAX_VISION_CORRECTION)) return;
                if (Math.abs(correction - previousHeadingCorrection) <= 0.4) {
                    odometry.setDeadline(Math.min(assistDeadline, System.nanoTime() + VISION_TURN_NS));
                    if (!turnTo(nominalHeading + (correction + previousHeadingCorrection) / 2)) {
                        // Restore the geometric aim within the original scoring budget.
                        odometry.setDeadline(Math.min(assistDeadline + VISION_TURN_NS, System.nanoTime() + VISION_TURN_NS));
                        turnTo(nominalHeading);
                    }
                    return;
                }
                previousHeadingCorrection = correction;
            }
            op.idle();
        }
    }
}
