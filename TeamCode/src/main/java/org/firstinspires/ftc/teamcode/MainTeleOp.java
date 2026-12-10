package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@TeleOp(name = "MainTeleOp")
public class MainTeleOp extends OpMode {

    private Drivetrain drivetrain;
    private Shooter shooter;
    private Intake intake;

    private boolean activeIntake = false;
    private boolean lastRb = false;
    private boolean lastLb = false;

    @Override
    public void init() {
        drivetrain = new Drivetrain(hardwareMap);
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);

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
        boolean currentRb = gamepad1.right_bumper;

        if (currentLb && !lastLb) {
            if (activeIntake) {
                activeIntake = false;
                intake.stop();
            }
            shooter.launch();
        }

        lastLb = currentLb;

        telemetry.addData("Shooter", shooter.isBusy() ? "MOVING" : "READY");

        if (currentRb && !lastRb) {
            activeIntake = !activeIntake;
        }

        lastRb = currentRb;

        if (activeIntake) {
            intake.intake();
        } else {
            intake.stop();
        }

        telemetry.addData("Drive", drive);
        telemetry.addData("Turn", turn);
        telemetry.addData("Intake", activeIntake);

        telemetry.addData("Shooter Left", shooter.getLeftPosition());
        telemetry.addData("Shooter Right", shooter.getRightPosition());

        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.stop();
        shooter.stop();
        intake.stop();
    }
}