package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Shooter {

    private static final int LAUNCH_TICKS = 101;
    private static final double LAUNCH_POWER = 1.0;

    private static final double RETURN_POWER = 0.1;
    private static final double RETURN_MIN_POWER = 0.05;
    private static final int SLOW_ZONE_TICKS = 24;
    private static final int HOME_TOLERANCE_TICKS = 3;
    private static final double PROGRESS_WINDOW_S = 0.8;
    private static final int MIN_PROGRESS_TICKS = 2;

    private static final double SYNC_GAIN = 0.002; // power per tick of skew
    private static final double MAX_TRIM = 0.015;
    private static final double SETTLE_S = 0.10;

    private enum State { IDLE, LAUNCHING, RETURNING, FAULT }

    private final DcMotor leftMotor;
    private final DcMotor rightMotor;
    private final ElapsedTime timer = new ElapsedTime();

    private State state = State.IDLE;
    private final int leftHome, rightHome;
    private final ElapsedTime cycle = new ElapsedTime();
    private double lastCycleSeconds, settledSince = -1;
    private String fault = "";
    private int previousLeft, previousRight;

    public Shooter(HardwareMap hardwareMap) {
        leftMotor = hardwareMap.get(DcMotor.class, "catapultLeft");
        rightMotor = hardwareMap.get(DcMotor.class, "catapultRight");

        leftMotor.setDirection(DcMotor.Direction.REVERSE);
        rightMotor.setDirection(DcMotor.Direction.FORWARD);

        leftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        leftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftHome = leftMotor.getCurrentPosition();
        rightHome = rightMotor.getCurrentPosition();
        stop();
    }

    public void launch() {
        if (isBusy()) return;
        int left = getLeftPosition() - leftHome, right = getRightPosition() - rightHome;
        cycle.reset();
        settledSince = -1;
        fault = "";
        resetProgress(left, right);
        if (atHome(left, right)) {
            state = State.LAUNCHING;
            setPower(LAUNCH_POWER);
        } else {
            // A fresh request away from home only retries the return.
            state = State.RETURNING;
            updateReturn(left, right);
        }
    }

    private void resetProgress(int left, int right) {
        previousLeft = left;
        previousRight = right;
        timer.reset();
    }

    public void update() {
        if (!isBusy()) return;
        int left = getLeftPosition() - leftHome, right = getRightPosition() - rightHome;
        if (state == State.LAUNCHING && right >= LAUNCH_TICKS) {
            if (left < MIN_PROGRESS_TICKS) {
                fail("No left encoder travel on launch");
                return;
            }
            state = State.RETURNING;
            resetProgress(left, right);
        }
        if (state == State.RETURNING && atHome(left, right)) {
            setPower(0);
            if (settledSince < 0) settledSince = cycle.seconds();
            if (cycle.seconds() - settledSince >= SETTLE_S) {
                lastCycleSeconds = cycle.seconds();
                state = State.IDLE;
            }
            resetProgress(left, right);
            return;
        }
        settledSince = -1;
        if (timer.seconds() >= PROGRESS_WINDOW_S) {
            boolean progressing;
            if (state == State.LAUNCHING) {
                progressing = left - previousLeft >= MIN_PROGRESS_TICKS
                        && right - previousRight >= MIN_PROGRESS_TICKS;
            } else {
                int previousError = Math.max(Math.abs(previousLeft), Math.abs(previousRight));
                int error = Math.max(Math.abs(left), Math.abs(right));
                progressing = previousError - error >= MIN_PROGRESS_TICKS
                        && (Math.abs(left) <= HOME_TOLERANCE_TICKS || left != previousLeft)
                        && (Math.abs(right) <= HOME_TOLERANCE_TICKS || right != previousRight);
            }
            if (!progressing) {
                fail("Insufficient encoder progress");
                return;
            }
            resetProgress(left, right);
        }
        if (state == State.RETURNING) updateReturn(left, right);
    }

    private boolean atHome(int left, int right) {
        return Math.abs(left) <= HOME_TOLERANCE_TICKS && Math.abs(right) <= HOME_TOLERANCE_TICKS;
    }

    private void updateReturn(int left, int right) {
        int skew = left - right;
        int remaining = Math.abs(left) > Math.abs(right) ? left : right;
        double sign = remaining > 0 ? -1 : 1;
        double base = returnPower(Math.abs(remaining));
        double trim = Math.max(-MAX_TRIM, Math.min(MAX_TRIM, sign * skew * SYNC_GAIN));
        leftMotor.setPower(sign * (base - Math.max(0, trim)));
        rightMotor.setPower(sign * (base - Math.max(0, -trim)));
    }

    private void fail(String message) {
        if (isBusy()) lastCycleSeconds = cycle.seconds();
        setPower(0);
        fault = message;
        state = State.FAULT;
    }

    public void addTelemetry(Telemetry telemetry) {
        int left = getLeftPosition(), right = getRightPosition();
        telemetry.addData("Shooter", state);
        telemetry.addData("Left current/home/error", "%d / %d / %+d", left, leftHome, left-leftHome);
        telemetry.addData("Right current/home/error", "%d / %d / %+d", right, rightHome, right-rightHome);
        telemetry.addData("Encoder skew (ticks)", (left-leftHome)-(right-rightHome));
        telemetry.addData("Cycle (s)", "%.2f", isBusy() ? cycle.seconds() : lastCycleSeconds);
        if (state == State.FAULT) telemetry.addData("Shooter fault", fault);
    }

    private double returnPower(int remainingTicks) {
        double progress = Math.min(1.0, Math.max(0.0, (double) remainingTicks / SLOW_ZONE_TICKS));
        return RETURN_MIN_POWER + (RETURN_POWER - RETURN_MIN_POWER) * progress;
    }

    public void stop() {
        if (isBusy()) fail("Cycle interrupted");
        else setPower(0);
    }

    public boolean isBusy() {
        return state == State.LAUNCHING || state == State.RETURNING;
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