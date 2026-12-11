package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Shooter {

    private static final int LAUNCH_TICKS = 101;
    private static final double LAUNCH_POWER = 1.0;
    private static final double LAUNCH_TIMEOUT_S = 1.0;

    private static final double RETURN_POWER = 0.1;
    private static final double RETURN_MIN_POWER = 0.05;
    private static final int SLOW_ZONE_TICKS = 24;
    private static final int HOME_TOLERANCE_TICKS = 3;
    private static final double RETURN_TIMEOUT_S = 5.0;

    private static final double SYNC_GAIN = 0.002; // power per tick of skew
    private static final double MAX_TRIM = 0.015;
    private static final int CRITICAL_SKEW_TICKS = 12;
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
    private boolean correctingOvershoot;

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
        if (state != State.IDLE) {
            return;
        }

        if (!atHome(getLeftPosition() - leftHome, getRightPosition() - rightHome)) {
            fail("Catapult outside home before launch");
            return;
        }
        cycle.reset();
        settledSince = -1;
        correctingOvershoot = false;
        state = State.LAUNCHING;
        timer.reset();
        setPower(LAUNCH_POWER);
    }

    public void update() {
        if (!isBusy()) return;
        int right = rightMotor.getCurrentPosition() - rightHome;
        if (state == State.LAUNCHING) {
            if (right < LAUNCH_TICKS && timer.seconds() < LAUNCH_TIMEOUT_S) return;
            state = State.RETURNING;
            timer.reset();
            if (Math.min(getLeftPosition() - leftHome, right) <= HOME_TOLERANCE_TICKS) {
                fail("No confirmed outbound encoder travel");
                return;
            }
        }
        updateReturn(getLeftPosition() - leftHome, right);
    }

    private boolean atHome(int left, int right) {
        return Math.abs(left) <= HOME_TOLERANCE_TICKS && Math.abs(right) <= HOME_TOLERANCE_TICKS;
    }

    private void updateReturn(int left, int right) {
        double elapsed = timer.seconds();
        int skew = left - right;
        if (elapsed >= RETURN_TIMEOUT_S) {
            fail("Return timed out");
        } else if (Math.abs(skew) >= CRITICAL_SKEW_TICKS) {
            fail("Critical encoder skew");
        } else if (atHome(left, right)) {
            setPower(0);
            if (settledSince < 0) settledSince = elapsed;
            if (elapsed - settledSince >= SETTLE_S) {
                lastCycleSeconds = cycle.seconds();
                state = State.IDLE;
            }
        } else {
            settledSince = -1;
            // Both shafts must have a common direction toward the home window.
            int low = Math.min(left, right), high = Math.max(left, right);
            boolean overshot = low < -HOME_TOLERANCE_TICKS;
            if ((overshot && high > HOME_TOLERANCE_TICKS) || (!overshot && correctingOvershoot)) {
                fail("No stable shared return direction");
                return;
            }
            correctingOvershoot |= overshot;
            double base = overshot ? RETURN_MIN_POWER : -returnPower(high);
            double trim = Math.max(-MAX_TRIM, Math.min(MAX_TRIM, skew * SYNC_GAIN));
            // Derate the leading motor only. Both commands retain the common sign.
            double sign = Math.signum(base);
            leftMotor.setPower(base - sign * Math.max(0, sign * trim));
            rightMotor.setPower(base - sign * Math.max(0, -sign * trim));
        }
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