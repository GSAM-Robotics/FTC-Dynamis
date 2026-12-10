package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.teamcode.control.Odometry;
import org.firstinspires.ftc.teamcode.autonomous.AutonomousConfig;
import org.firstinspires.ftc.teamcode.autonomous.Routes;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.vision.VisionSubsystem;

@Autonomous(name = "MainAutonomous")
public class MainAutonomous extends LinearOpMode {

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
        shooter = new Shooter(hardwareMap);
        vision = new VisionSubsystem(hardwareMap);
        odometry = new Odometry(leftMotor, rightMotor, imu, drivetrain,
                this,
                0.045,
                560.0
        );
        config = new AutonomousConfig(this);
        routes = new Routes(this, odometry, drivetrain, shooter, vision.getAprilTags(), config);

        config.selectConfiguration();

        waitForStart();

        if (isStopRequested()) {
            vision.close();
            return;
        }

        odometry.reset();
        routes.execute();
        drivetrain.stop();
        shooter.stop();
        vision.close();
    }
}