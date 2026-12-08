package org.firstinspires.ftc.teamcode.autonomous;

import org.firstinspires.ftc.teamcode.control.Odometry;

public class Routes {

    private final Odometry odometry;
    private final AutonomousConfig config;

    private static final double ROBOT_WIDTH = 0.44;
    private static final double ROBOT_LENGTH = 0.44;

    public Routes(Odometry odometry, AutonomousConfig config) {
        this.odometry = odometry;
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

    }

    private void route2() {

    }
}