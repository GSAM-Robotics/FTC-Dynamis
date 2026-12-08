package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

public class AutonomousConfig {

    private final LinearOpMode opMode;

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
                selectedOption = Math.min(1, selectedOption + 1);
            }

            if ((left && !lastLeft) || (right && !lastRight)) {

                if (selectedOption == 0) {
                    isBlue = !isBlue;
                }

                if (selectedOption == 1) {
                    route = route == 1 ? 2 : 1;
                }
            }

            lastUp = up;
            lastDown = down;
            lastLeft = left;
            lastRight = right;

            opMode.telemetry.addLine("AUTONOMOUS CONFIG");

            opMode.telemetry.addData(
                    selectedOption == 0 ? "> Alliance" : "Alliance",
                    isBlue ? "BLUE" : "RED"
            );

            opMode.telemetry.addData(
                    selectedOption == 1 ? "> Route" : "Route",
                    route
            );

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