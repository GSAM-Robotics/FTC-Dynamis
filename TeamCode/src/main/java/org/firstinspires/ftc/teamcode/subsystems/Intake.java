package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {

    private static final double INTAKE_POWER = 1.0;

    private final CRServo servoLeft;
    private final CRServo servoRight;

    public Intake(HardwareMap hardwareMap) {
        servoLeft = hardwareMap.get(CRServo.class, "servoLeft");
        servoRight = hardwareMap.get(CRServo.class, "servoRight");

        servoRight.setDirection(CRServo.Direction.REVERSE);

        stop();
    }

    public void intake() {
        setPower(INTAKE_POWER);
    }
    public void outtake() {setPower(-INTAKE_POWER);}
    public void stop() {
        setPower(0.0);
    }

    private void setPower(double power) {
        servoLeft.setPower(power);
        servoRight.setPower(power);
    }
}