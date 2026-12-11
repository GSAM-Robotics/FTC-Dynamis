package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

public class AutonomousConfig {

    private final LinearOpMode opMode;

    public enum Strategy { PARK_ONLY, SCORE_FIRST, SCORE_SECOND, TEST }
    private Strategy strategy = Strategy.PARK_ONLY;
    public Strategy strategy() { return strategy; }

    private boolean isBlue = false;
    private int route = 1;

    private int selectedOption = 0;

    private boolean lastUp = false;
    private boolean lastDown = false;
    private boolean lastLeft = false;
    private boolean lastRight = false;

    public AutonomousConfig(LinearOpMode opMode) {
        this.opMode = opMode;
    }

    public void selectConfiguration() {

        while (opMode.opModeInInit()) {

            boolean up = opMode.gamepad1.dpad_up;
            boolean down = opMode.gamepad1.dpad_down;
            boolean left = opMode.gamepad1.dpad_left;
            boolean right = opMode.gamepad1.dpad_right;

            if (up && !lastUp) {
                selectedOption = Math.max(0, selectedOption - 1);
            }

            if (down && !lastDown) {
                selectedOption = Math.min(2, selectedOption + 1);
            }

            if ((left && !lastLeft) || (right && !lastRight)) {

                if (selectedOption == 0) {
                    isBlue = !isBlue;
                }

                if (selectedOption == 1) {
                    Strategy[] options = Strategy.values();
                    int direction = left && !lastLeft ? -1 : 1;
                    strategy = options[(strategy.ordinal() + direction + options.length) % options.length];
                }
                if (selectedOption == 2 && strategy != Strategy.TEST) {
                    route = route == 1 ? 2 : 1;
                }
            }

            lastUp = up;
            lastDown = down;
            lastLeft = left;
            lastRight = right;

            opMode.telemetry.addLine("AUTONOMOUS CONFIG");
            if (org.firstinspires.ftc.teamcode.control.Odometry.needsCalibration())
                opMode.telemetry.addLine("Calibrate motion PID: zero gains");

            opMode.telemetry.addData(
                    selectedOption == 0 ? "> Alliance" : "Alliance",
                    isBlue ? "BLUE" : "RED"
            );

            opMode.telemetry.addData(
                    selectedOption == 2 ? "> Route" : "Route",
                    strategy == Strategy.TEST ? "N/A" : route
            );

            opMode.telemetry.addData(selectedOption == 1 ? "> Strategy" : "Strategy", strategy);
            if (strategy != Strategy.TEST) {
                double[] s = Routes.start(this);
                opMode.telemetry.addData("Start (m, m, deg)", "%.4f %.4f %.0f", s[0], s[1], s[2]);
            } else opMode.telemetry.addLine("TEST: clear rotation area");
            opMode.telemetry.update();
            opMode.idle();
        }
    }

    public boolean isBlue() {
        return isBlue;
    }

    public int getRoute() {
        return route;
    }
}