package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Shooter {

    private static final int LAUNCH_TICKS = 150;
    private static final double LAUNCH_POWER = 1.0;
    private static final double LAUNCH_TIMEOUT_S = 1.0;

    private static final double RETURN_POWER = 0.18;
    private static final double RETURN_MIN_POWER = 0.08;
    private static final int SLOW_ZONE_TICKS = 70;
    private static final int HOME_TOLERANCE_TICKS = 3;
    private static final double RETURN_TIMEOUT_S = 5.0;

    private enum State { IDLE, LAUNCHING, RETURNING }

    private final DcMotor leftMotor;
    private final DcMotor rightMotor;
    private final ElapsedTime timer = new ElapsedTime();

    private State state = State.IDLE;
    private final int homePosition;

    public Shooter(HardwareMap hardwareMap) {
        leftMotor = hardwareMap.get(DcMotor.class, "catapultLeft");
        rightMotor = hardwareMap.get(DcMotor.class, "catapultRight");

        leftMotor.setDirection(DcMotor.Direction.REVERSE);
        rightMotor.setDirection(DcMotor.Direction.FORWARD);

        leftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        leftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        homePosition = rightMotor.getCurrentPosition();
        stop();
    }

    public void launch() {
        if (state != State.IDLE) {
            return;
        }
        state = State.LAUNCHING;
        timer.reset();
        setPower(LAUNCH_POWER);
    }

    public void update() {
        if (state == State.IDLE) {
            return;
        }

        int displacement = rightMotor.getCurrentPosition() - homePosition;

        if (state == State.LAUNCHING) {
            if (displacement >= LAUNCH_TICKS || timer.seconds() >= LAUNCH_TIMEOUT_S) {
                state = State.RETURNING;
                timer.reset();
                setPower(-returnPower(displacement));
            }
        } else if (displacement <= HOME_TOLERANCE_TICKS || timer.seconds() >= RETURN_TIMEOUT_S) {
            stop();
        } else {
            setPower(-returnPower(displacement));
        }
    }

    private double returnPower(int remainingTicks) {
        double progress = Math.min(1.0, Math.max(0.0, (double) remainingTicks / SLOW_ZONE_TICKS));
        return RETURN_MIN_POWER + (RETURN_POWER - RETURN_MIN_POWER) * progress;
    }

    public void stop() {
        setPower(0);
        state = State.IDLE;
    }

    public boolean isBusy() {
        return state != State.IDLE;
    }

    public int getLeftPosition() {
        return leftMotor.getCurrentPosition();
    }

    public int getRightPosition() {
        return rightMotor.getCurrentPosition();
    }

    private void setPower(double power) {
        leftMotor.setPower(power);
        rightMotor.setPower(power);
    }
}