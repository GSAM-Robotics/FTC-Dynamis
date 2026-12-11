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
    // Horizontal distance from robot centre (floor projection) to raised CELL centre.
    private static final double FIRST_SHOOTING_DISTANCE = WALL - CELL_X;
    private static final double SECOND_SHOOTING_DISTANCE = WALL + CELL_Y;
    private static final double WALL_POSE_TOLERANCE = 0.015;
    // Camera origin in robot forward/left/up axes, metres. Upright camera.
    private static final double CAMERA_FORWARD = -0.22, CAMERA_LEFT = 0, CAMERA_HEIGHT = 0.45;
    private static final double CAMERA_PITCH = 0, CAMERA_YAW = 180, SHOOTER_YAW = 180;
    private static final double CLUSTER_TO_CELL_FORWARD = 0, CLUSTER_TO_CELL_LEFT = 0;
    private static final double AIM_DEG = 2;
    private static final double MAX_ALIGN_DEG = 8, MAX_ALIGN_METRES = 0.07;
    private static final double TURN_GAIN = 0.015;
    private static final double MATCH_SECONDS = 29.5, PARK_RESERVE = 11;
    private static final double CYCLE_SECONDS = 6.1;
    // Enable only after surveying the cluster origin in its stable raised state.
    private static final boolean SURVEYED_RAISED_CELL = false;

    private final LinearOpMode op;
    private final Odometry odometry;
    private final Drivetrain drive;
    private final Shooter shooter;
    private final AprilTagDetector tags;
    private final AutonomousConfig config;
    private final int alliance;
    private long end, scoreEnd;

    public Routes(LinearOpMode op, Odometry odometry, Drivetrain drive, Shooter shooter,
                  AprilTagDetector tags, AutonomousConfig config) {
        this.op = op;
        this.odometry = odometry;
        this.drive = drive;
        this.shooter = shooter;
        this.tags = tags;
        this.config = config;
        alliance = config.isBlue() ? -1 : 1;
    }

    static double[] start(AutonomousConfig c) {
        boolean one = c.getRoute() == 1;
        double[] s;
        switch (c.strategy()) {
            case SCORE_FIRST: s = one ? new double[]{WALL,-0.5*TILE,180} : new double[]{2*TILE-HALF_ROBOT,-WALL,90}; break;
            case SCORE_SECOND: s = one ? new double[]{-WALL,-2*TILE+HALF_ROBOT,0} : new double[]{HALF_ROBOT,-WALL,90}; break;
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
        if (!one && !go(side * ENTRY_X, LANE_Y)) return;
        // FIRST uses the end wall. SECOND uses the alliance wall to clear the FLOWER.
        double stageX = first ? BAY_X : -CELL_X;
        double stageY = first ? CELL_Y : LANE_Y;
        double wallHeading = first ? 0 : 270;
        boolean enteredWallApproach = false;
        if (tags != null) {
            odometry.setDeadline(scoreEnd);
            boolean staged;
            if (first) {
                staged = go(stageX, one ? alliance * odometry.getPose().y : LANE_Y)
                        && go(stageX, stageY);
            } else {
                staged = go(alliance * odometry.getPose().x, LANE_Y) && go(stageX, stageY);
            }
            boolean ready = false;
            if (staged && face(wallHeading) && align(first, true) && face(wallHeading)) {
                Odometry.Pose pose = odometry.getPose();
                double wallX = first ? CELL_X + FIRST_SHOOTING_DISTANCE : -CELL_X;
                double wallY = first ? CELL_Y : CELL_Y - SECOND_SHOOTING_DISTANCE;
                double lateralError = first ? pose.y - alliance*wallY : pose.x - alliance*wallX;
                double travel = first ? wallX - alliance*pose.x : alliance*pose.y - wallY;
                if (Math.abs(lateralError) <= WALL_POSE_TOLERANCE && travel > 0 && active(scoreEnd)) {
                    enteredWallApproach = true;
                    odometry.driveDistance(travel);
                    ready = odometry.succeeded() && align(first, false);
                    pose = odometry.getPose();
                    ready &= Math.hypot(pose.x-alliance*wallX, pose.y-alliance*wallY) <= WALL_POSE_TOLERANCE
                            && Math.abs(Math.IEEEremainder(pose.thetaDeg-wallHeading-(alliance<0?180:0),360)) <= 1;
                }
            }
            if (ready && active(scoreEnd - (long)(CYCLE_SECONDS * 1e9))) {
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
        }
        odometry.setDeadline(end);
        if (enteredWallApproach) {
            // Back away on the docking axis before permitting another turn.
            Odometry.Pose pose = odometry.getPose();
            double retreat = first ? alliance*pose.x-stageX : stageY-alliance*pose.y;
            if (retreat > 0.01) {
                odometry.driveDistance(-retreat);
                if (!odometry.succeeded()) return;
            }
        }
        park(first);
    }

    private void test() { odometry.turnRight(90); }

    private boolean active(long limit) { return op.opModeIsActive() && System.nanoTime() < limit; }

    private boolean face(double redDegrees) {
        return turnTo(redDegrees + (alliance < 0 ? 180 : 0));
    }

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
        if (Math.abs(x) > 1.48 || y > -0.20 || y < -1.48 ||
                (y > LANE_Y + 0.05 && Math.abs(x) < 0.94)) return;
        if (!go(x, LANE_Y)) return;
        double slot = first ? NEAR_SLOT : FAR_SLOT;
        if (go(slot, LANE_Y)) go(slot, PARK_Y);
    }

    private boolean align(boolean first, boolean allowTurn) {
        String name = (config.isBlue() ? "BLUE " : "RED ") +
                ((first != config.isBlue()) ? "AUDIENCE" : "SCORING");
        long limit = Math.min(scoreEnd - (long)(CYCLE_SECONDS*1e9),
                System.nanoTime() + (first ? 3L : 5L)*1000000000L);
        Odometry.Pose initial = odometry.getPose();
        long lastFrame = 0, stableStart = 0;
        int count = 0;
        try {
            while (active(limit)) {
                odometry.update();
                AprilTagClusterDetection d = tags.scorable(name);
                if (d == null) {
                    drive.stop(); count = 0; op.idle(); continue;
                }
                if (d.frameAcquisitionNanoTime == lastFrame) { op.idle(); continue; }
                if (d.frameAcquisitionNanoTime - lastFrame > 200000000L) count = 0;
                lastFrame = d.frameAcquisitionNanoTime;
                double pitch = Math.toRadians(CAMERA_PITCH), yaw = Math.toRadians(CAMERA_YAW);
                double f = 0.0254*(d.ftcPose.y*Math.cos(pitch) - d.ftcPose.z*Math.sin(pitch));
                double l = -0.0254*d.ftcPose.x;
                double forward = CAMERA_FORWARD + f*Math.cos(yaw) - l*Math.sin(yaw);
                double left = CAMERA_LEFT + f*Math.sin(yaw) + l*Math.cos(yaw);
                double approach = Math.toRadians((first ? 180 : 0) + (alliance < 0 ? 180 : 0));
                double axis = approach - odometry.getPose().thetaRad;
                forward += CLUSTER_TO_CELL_FORWARD*Math.cos(axis) - CLUSTER_TO_CELL_LEFT*Math.sin(axis);
                left += CLUSTER_TO_CELL_FORWARD*Math.sin(axis) + CLUSTER_TO_CELL_LEFT*Math.cos(axis);
                double angle = Math.IEEEremainder(Math.toDegrees(Math.atan2(left,forward))-SHOOTER_YAW,360);
                Odometry.Pose pose = odometry.getPose();
                if (!Double.isFinite(angle) || !(d.ftcPose.y > 0) || Math.abs(angle)>MAX_ALIGN_DEG ||
                        Math.hypot(pose.x-initial.x,pose.y-initial.y)>MAX_ALIGN_METRES ||
                        Math.abs(Math.IEEEremainder(pose.thetaDeg-initial.thetaDeg,360))>MAX_ALIGN_DEG) return false;
                if (Math.abs(angle)<=AIM_DEG) {
                    drive.stop();
                    if (count++ == 0) stableStart = lastFrame;
                    if (count >= 3 && lastFrame-stableStart >= 250000000L) {
                        if (SURVEYED_RAISED_CELL) {
                            // In the stable upright state the cluster's +X baseline is horizontal.
                            // Convert its first rotation-matrix column from optical right/down/forward.
                            if (d.rawPose != null) {
                                double right = d.rawPose.R.get(0,0);
                                double down = d.rawPose.R.get(1,0);
                                double opticalForward = d.rawPose.R.get(2,0);
                                double levelForward = opticalForward*Math.cos(pitch) + down*Math.sin(pitch);
                                double relativeAxis = yaw + Math.atan2(-right,levelForward);
                                double heading = approach - Math.PI/2 - relativeAxis;
                                double c = Math.cos(heading), s = Math.sin(heading);
                                double x = alliance*(first ? CELL_X : -CELL_X) - forward*c + left*s;
                                double y = alliance*CELL_Y - forward*s - left*c;
                                if (Math.hypot(x-pose.x,y-pose.y)<=0.08 &&
                                        Math.abs(Math.IEEEremainder(Math.toDegrees(heading)-pose.thetaDeg,360))<=5)
                                    odometry.setPose(x,y,Math.toDegrees(heading));
                            }
                        }
                        return true;
                    }
                } else {
                    count = 0;
                    if (!allowTurn) return false;
                    double turn = angle*TURN_GAIN;
                    drive.setPower(-turn, turn);
                }
                op.idle();
            }
            return false;
        } finally { drive.stop(); odometry.update(); }
    }
}
