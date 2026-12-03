package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@TeleOp(name = "MainTeleOp")
public class MainTeleOp extends OpMode {

    private Drivetrain drivetrain;
    private Shooter shooter;
    private CRServo servoLeft;
    private CRServo servoRight;

    private boolean activeIntaker = false;
    private boolean lastRb = false;
    private boolean lastLb = false;

    @Override
    public void init() {
        drivetrain = new Drivetrain(hardwareMap);
        shooter = new Shooter(hardwareMap);

        servoLeft = hardwareMap.get(CRServo.class, "servoLeft");
        servoRight = hardwareMap.get(CRServo.class, "servoRight");

        servoRight.setDirection(CRServo.Direction.REVERSE);

        servoLeft.setPower(0.0);
        servoRight.setPower(0.0);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        double drive = -gamepad1.right_stick_y;
        double turn = gamepad1.left_stick_x;

        drivetrain.arcadeDrive(drive, turn);
        shooter.update();

        boolean currentLb = gamepad1.left_bumper;

        if (currentLb && !lastLb) {
            shooter.launchRightMotorTest(56);
        }

        lastLb = currentLb;

        telemetry.addData("Shooter Status",
                shooter.hasFailed() ? "FALHA" :
                        shooter.isFinished() ? "PRONTO" : "EM MOVIMENTO");

        telemetry.addData("Shooter Failure", shooter.getFailureReason());
        telemetry.addData("Recovery Attempted", shooter.wasRecoveryAttempted());
        telemetry.addData("Recovery Status", shooter.getRecoveryStatus());
        telemetry.addData("Recovery Successful", shooter.wasRecoverySuccessful());
        telemetry.addData("Shooter Sync", shooter.getSyncStatus());
        telemetry.addData("Returning", shooter.isReturning());

        boolean currentRb = gamepad1.right_bumper;

        if (currentRb && !lastRb) {
            activeIntaker = !activeIntaker;
        }

        lastRb = currentRb;

        if (activeIntaker) {
            servoLeft.setPower(1.0);
            servoRight.setPower(1.0);
        } else {
            servoLeft.setPower(0.0);
            servoRight.setPower(0.0);
        }

        telemetry.addData("Drive", drive);
        telemetry.addData("Turn", turn);
        telemetry.addData("Intake", activeIntaker);

        telemetry.addData("Shooter Left", shooter.getLeftPosition());
        telemetry.addData("Shooter Right", shooter.getRightPosition());
        telemetry.addData("Shooter Error", shooter.getSynchronizationError());
        telemetry.addData("Sync Status", shooter.getSyncStatus());
        telemetry.addData("Returning", shooter.isReturning());
        telemetry.addData("Left Busy", shooter.isLeftBusy());
        telemetry.addData("Right Busy", shooter.isRightBusy());
        telemetry.addData("Left Target", shooter.getLeftTarget());
        telemetry.addData("Right Target", shooter.getRightTarget());
        telemetry.addData("Left Position", shooter.getLeftPosition());
        telemetry.addData("Right Position", shooter.getRightPosition());
        telemetry.addData("Left Target", shooter.getLeftTarget());
        telemetry.addData("Right Target", shooter.getRightTarget());

        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.stop();
        shooter.stop();
        servoLeft.setPower(0.0);
        servoRight.setPower(0.0);
    }
}