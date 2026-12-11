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
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.vision.VisionSubsystem;

@Autonomous(name = "MainAutonomous")
public class MainAutonomous extends LinearOpMode {

    private static final double WHEEL_RADIUS_M = 0.045, TICKS_PER_REVOLUTION = 560.0;
    private Drivetrain drivetrain;
    private Shooter shooter;
    private AutonomousConfig config;
    private Routes routes;
    private Odometry odometry;
    private VisionSubsystem vision;
    private DcMotor leftMotor;
    private DcMotor rightMotor;
    private IMU imu;

    @Override
    public void runOpMode() {
        leftMotor = hardwareMap.get(DcMotor.class, "leftMotor");
        rightMotor = hardwareMap.get(DcMotor.class, "rightMotor");
        imu = hardwareMap.get(IMU.class, "imu");

        drivetrain = new Drivetrain(hardwareMap);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        odometry = new Odometry(leftMotor, rightMotor, imu, drivetrain,
                this,
                WHEEL_RADIUS_M,
                TICKS_PER_REVOLUTION
        );
        config = new AutonomousConfig(this);
        try {
            config.selectConfiguration();

            waitForStart();

            if (isStopRequested()) return;
            long startTime = System.nanoTime();
            if (config.strategy() == AutonomousConfig.Strategy.SCORE_FIRST ||
                    config.strategy() == AutonomousConfig.Strategy.SCORE_SECOND) {
                shooter = new Shooter(hardwareMap);
                try { vision = new VisionSubsystem(hardwareMap); }
                catch (RuntimeException e) { telemetry.log().add("Camera unavailable: " + e.getMessage()); }
            }
            routes = new Routes(this, odometry, drivetrain, shooter, vision == null ? null : vision.getAprilTags(), config);

            routes.execute(startTime);
        } finally {
            drivetrain.stop();
            if (shooter != null) shooter.stop();
            if (vision != null) vision.close();
        }
    }
}