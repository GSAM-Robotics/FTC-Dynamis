package org.firstinspires.ftc.teamcode.scripts;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class RightMotorTest {

    private static final int DECELERATION_DISTANCE = 100;

    private static final double MIN_POWER = 0.15;
    private static final double MAX_POWER = 1.0;
    private final DcMotor leftMotor;
    private final DcMotor rightMotor;

    private boolean rightMotorTest = false;

    private static final double TICKS_PER_MOTOR_REV = 28.0;
    private static double GEAR_RATIO = 1.0;
    private static final int MAX_SYNC_ERROR = 2;
    private static final int CRITICAL_SYNC_ERROR = 5;
    public enum FailureReason {
        NONE,
        SYNC_ERROR,
        TIMEOUT,
        INVALID_TICKS,
        STOPPED

    }

    public enum SyncStatus {
        SYNCHRONIZED,
        LEFT_AHEAD,
        RIGHT_AHEAD,
        CRITICAL_ERROR
    }
    public enum RecoveryStatus {
        NOT_NEEDED,
        REQUIRED,
        IN_PROGRESS,
        SUCCESSFUL,
        FAILED
    }
    public RecoveryStatus getRecoveryStatus() {
        return recoveryStatus;
    }

    private static double getTicksPerOutputRev() {
        return TICKS_PER_MOTOR_REV * GEAR_RATIO;
    }

    private int leftStart;
    private int rightStart;

    private boolean returning;
    private boolean busy;
    private boolean failed;
    private boolean recoveryAttempted;
    private boolean recoverySuccessful;
    private FailureReason failureReason = FailureReason.NONE;
    private RecoveryStatus recoveryStatus = RecoveryStatus.NOT_NEEDED;



    private long movementStartTime;

    private static final long TIMEOUT_MS = 3000;

    public RightMotorTest(HardwareMap hardwareMap) {
        leftMotor = hardwareMap.get(DcMotor.class, "catapultLeft");
        rightMotor = hardwareMap.get(DcMotor.class, "catapultRight");

        leftMotor.setPower(0);
        rightMotor.setPower(0);

        leftMotor.setDirection(DcMotor.Direction.REVERSE);
        rightMotor.setDirection(DcMotor.Direction.FORWARD);

        leftMotor.setTargetPosition(leftMotor.getCurrentPosition());
        rightMotor.setTargetPosition(rightMotor.getCurrentPosition());

        leftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        leftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftStart = leftMotor.getCurrentPosition();
        rightStart = rightMotor.getCurrentPosition();
    }

    public void launch(int ticks) {
        if (busy) {
            return;
        }

        if (ticks <= 0) {
            failed = true;
            failureReason = FailureReason.INVALID_TICKS;
            return;
        }
        recoveryAttempted = false;
        recoverySuccessful = false;

        leftStart = leftMotor.getCurrentPosition();
        rightStart = rightMotor.getCurrentPosition();

        leftMotor.setTargetPosition(leftStart + ticks);
        rightMotor.setTargetPosition(rightStart + ticks);

        leftMotor.setPower(1.0);
        rightMotor.setPower(1.0);

        movementStartTime = System.nanoTime();

        failed = false;
        failureReason = FailureReason.NONE;
        returning = false;
        busy = true;
    }
    public void launchRightMotorTest(int ticks) {
        if (busy || ticks <= 0) return;

        leftMotor.setPower(0);

        rightStart = rightMotor.getCurrentPosition();

        rightMotor.setTargetPosition(rightStart + ticks);
        rightMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightMotor.setPower(MAX_POWER);

        movementStartTime = System.nanoTime();

        failed = false;
        returning = false;
        busy = true;
        rightMotorTest = true;
    }
    private void updateRightMotorTest() {
        if (!busy) return;

        long elapsedTime =
                (System.nanoTime() - movementStartTime) / 1_000_000;

        if (elapsedTime >= TIMEOUT_MS) {
            rightMotor.setPower(0);
            failed = true;
            failureReason = FailureReason.TIMEOUT;
            busy = false;
            returning = false;
            rightMotorTest = false;
            return;
        }
        if (rightMotor.isBusy()) {
            updateDeceleration();
        }

        if (!returning) {
            if (!rightMotor.isBusy()) {
                returning = true;

                rightMotor.setTargetPosition(rightStart);
                rightMotor.setPower(MAX_POWER);

                movementStartTime = System.nanoTime();
            }
        } else {
            if (!rightMotor.isBusy()) {
                rightMotor.setPower(0);
                busy = false;
                returning = false;
                failed = false;
                rightMotorTest = false;
            }
        }
    }
    public void update() {

        if (rightMotorTest) {
            updateRightMotorTest();
            return;
        }

        if (!busy) {
            return;
        }

        int syncError = getSynchronizationError();

        if (syncError >= CRITICAL_SYNC_ERROR) {
            leftMotor.setPower(0);
            rightMotor.setPower(0);

            failed = true;
            failureReason = FailureReason.SYNC_ERROR;
            recoveryStatus = RecoveryStatus.REQUIRED;
            recoverySuccessful = false;
            busy = false;
            returning = false;
            return;
        }

        long elapsedTime = (System.nanoTime() - movementStartTime) / 1_000_000;

        if (elapsedTime >= TIMEOUT_MS) {
            leftMotor.setPower(0);
            rightMotor.setPower(0);

            failed = true;
            failureReason = FailureReason.TIMEOUT;
            recoveryStatus = RecoveryStatus.REQUIRED;
            recoverySuccessful = false;
            busy = false;
            returning = false;
            return;
        }

        if (!returning) {

            if (!leftMotor.isBusy() && !rightMotor.isBusy()) {

                returning = true;

                leftMotor.setTargetPosition(leftStart);
                rightMotor.setTargetPosition(rightStart);

                leftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                rightMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);

                leftMotor.setPower(1.0);
                rightMotor.setPower(1.0);

                movementStartTime = System.nanoTime();
            }
        }

        else {

            if (!leftMotor.isBusy() && !rightMotor.isBusy()) {

                leftMotor.setPower(0);
                rightMotor.setPower(0);

                busy = false;
                returning = false;
                failed = false;
            }
        }
    }
    private void updateDeceleration() {
        int currentPosition = rightMotor.getCurrentPosition();
        int targetPosition = rightMotor.getTargetPosition();

        int remainingTicks = Math.abs(targetPosition - currentPosition);

        double power;

        if (remainingTicks >= DECELERATION_DISTANCE) {
            power = MAX_POWER;
        } else {
            double progress = (double) remainingTicks / DECELERATION_DISTANCE;

            power = MIN_POWER + (MAX_POWER - MIN_POWER) * progress;
        }

        rightMotor.setPower(power);
    }

    public boolean isFinished() {
        return !busy;
    }

    public boolean isLeftBusy() {
        return leftMotor.isBusy();
    }

    public boolean isRightBusy() {
        return rightMotor.isBusy();
    }

    public int getLeftTarget() {
        return leftMotor.getTargetPosition();
    }

    public int getRightTarget() {
        return rightMotor.getTargetPosition();
    }

    public boolean isReturning() {
        return returning;
    }

    public boolean hasFailed() {
        return failed;
    }
    public boolean wasRecoveryAttempted() {
        return recoveryAttempted;
    }

    public boolean wasRecoverySuccessful() {
        return recoverySuccessful;
    }
    public FailureReason getFailureReason() {
        return failureReason;
    }

    public int getLeftPosition() {
        return leftMotor.getCurrentPosition();
    }

    public int getRightPosition() {
        return rightMotor.getCurrentPosition();
    }

    public void stop() {
        leftMotor.setPower(0);
        rightMotor.setPower(0);

        if (busy) {
            failed = true;
            failureReason = FailureReason.STOPPED;
        }
        busy = false;
        returning = false;
    }

    public void enableRightMotorTest() {
        rightMotorTest = true;
    }

    public void disableRightMotorTest() {
        rightMotorTest = false;
    }

    private int getLeftDisplacement() {
        return leftMotor.getCurrentPosition() - leftStart;
    }

    private int getRightDisplacement() {
        return rightMotor.getCurrentPosition() - rightStart;
    }

    public int getSynchronizationError() {
        return Math.abs(
                getLeftDisplacement() - getRightDisplacement()
        );
    }

    public boolean isSynchronized() {
        return getSynchronizationError() <= MAX_SYNC_ERROR;

    }

    public SyncStatus getSyncStatus()

    {
        int error = getSynchronizationError();

        if (error >= CRITICAL_SYNC_ERROR) {
            return SyncStatus.CRITICAL_ERROR;
        }

        if (error <= MAX_SYNC_ERROR) {
            return SyncStatus.SYNCHRONIZED;
        }

        if (getLeftDisplacement() > getRightDisplacement()) {
            return SyncStatus.LEFT_AHEAD;
        }

        return SyncStatus.RIGHT_AHEAD;
    }
}