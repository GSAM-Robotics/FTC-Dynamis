package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.teamcode.control.Odometry;
import org.firstinspires.ftc.teamcode.autonomous.AutonomousConfig;
import org.firstinspires.ftc.teamcode.autonomous.Routes;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.vision.WebcamTest;

@Autonomous(name = "MainAutonomous")
public class MainAutonomous extends LinearOpMode {

private Drivetrain drivetrain;
private AutonomousConfig config;
private Routes routes;
private Odometry odometry;
private WebcamTest webcam;
private DcMotor leftMotor;
private DcMotor rightMotor;
private IMU imu;

@Override
public void runOpMode() {
    leftMotor = hardwareMap.get(DcMotor.class, "leftMotor");
    rightMotor = hardwareMap.get(DcMotor.class, "rightMotor");
    imu = hardwareMap.get(IMU.class, "imu");
    imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot (
            RevHubOrientationOnRobot.LogoFacingDirection.DOWN,
            RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD
    )
    ));

    drivetrain = new Drivetrain(hardwareMap);
    webcam = new WebcamTest(hardwareMap);
    odometry = new Odometry(leftMotor, rightMotor, imu, drivetrain,
            this,
            0.045,
            560.0
    );
    config = new AutonomousConfig(this);
    routes = new Routes(odometry, config);

    config.selectConfiguration();

    waitForStart();

    if (isStopRequested()) {
        webcam.close();
        return;
    }

    odometry.reset();
    routes.execute();
    drivetrain.stop();
    webcam.close();

    }
}