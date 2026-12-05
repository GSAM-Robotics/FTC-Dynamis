package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.SocketTimeoutException;

@TeleOp(name = "Gesture Control")
public class GestureControl extends LinearOpMode {

    private static final int PORT = 5005;
    private static final double SPEED = 0.5;
    private static final double TURN_SPEED = 0.4;
    private static final double HEADING_GAIN = 0.02;     // straight-line correction
    private static final double MAX_CORRECTION = 0.15;
    private static final long DRIVE_DANCE_MS = 450;      // time in each direction
    private static final long TURN_DANCE_MS = 350;

    private DcMotor leftMotor, rightMotor;
    private IMU imu;

    private volatile String lastGesture = "NONE";
    private volatile long lastPacketTime = 0;
    private volatile boolean listening = true;
    private volatile String networkError = "";

    @Override
    public void runOpMode() {
        leftMotor = hardwareMap.get(DcMotor.class, "leftMotor");
        rightMotor = hardwareMap.get(DcMotor.class, "rightMotor");
        leftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        rightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        leftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        imu = hardwareMap.get(IMU.class, "imu");
        // adjust to match how the Control Hub is mounted on the robot
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));

        Thread receiver = new Thread(this::listen);
        receiver.start();

        try {
            while (!isStarted() && !isStopRequested()) {
                showTelemetry(currentGesture());
                sleep(50);
            }

            String previous = "NONE";
            double targetHeading = yaw();
            ElapsedTime gestureTimer = new ElapsedTime();

            while (opModeIsActive()) {
                String gesture = currentGesture();
                if (!gesture.equals(previous)) {
                    // new gesture: restart the dance and lock the current heading
                    gestureTimer.reset();
                    targetHeading = yaw();
                    previous = gesture;
                }
                long t = (long) gestureTimer.milliseconds();

                switch (gesture) {
                    case "PALM":
                        driveStraight(SPEED, targetHeading);
                        break;
                    case "FIST":
                        driveStraight(-SPEED, targetHeading);
                        break;
                    case "LEFT":
                        drive(-TURN_SPEED, TURN_SPEED);
                        break;
                    case "RIGHT":
                        drive(TURN_SPEED, -TURN_SPEED);
                        break;
                    case "SHAKA":
                        driveStraight(SPEED * danceSign(t, DRIVE_DANCE_MS), targetHeading);
                        break;
                    case "OK": {
                        double power = TURN_SPEED * danceSign(t, TURN_DANCE_MS);
                        drive(-power, power);
                        break;
                    }
                    default:
                        drive(0, 0);
                }
                showTelemetry(gesture);
                idle();
            }
        } finally {
            drive(0, 0);
            listening = false;
        }
    }

    /** Receives the gestures sent by the laptop. */
    private void listen() {
        try (DatagramSocket socket = new DatagramSocket(PORT)) {
            socket.setSoTimeout(200);
            byte[] buffer = new byte[64];
            while (listening) {
                DatagramPacket packet = new DatagramPacket(buffer, buffer.length);
                try {
                    socket.receive(packet);
                    lastGesture = new String(packet.getData(), 0, packet.getLength()).trim();
                    lastPacketTime = System.currentTimeMillis();
                } catch (SocketTimeoutException ignored) {
                    // no packet in this interval
                }
            }
        } catch (Exception e) {
            networkError = e.toString();
        }
    }

    /** If the laptop stops sending for 0.5 s, the robot stops. */
    private String currentGesture() {
        return System.currentTimeMillis() - lastPacketTime > 500 ? "NONE" : lastGesture;
    }

    private void showTelemetry(String gesture) {
        boolean connected = System.currentTimeMillis() - lastPacketTime <= 500;
        telemetry.addData("Laptop", connected ? "connected" : "no signal");
        telemetry.addData("Gesture", gesture);
        telemetry.addData("Power", "L %.2f  R %.2f", leftMotor.getPower(), rightMotor.getPower());
        if (!networkError.isEmpty()) telemetry.addData("Network error", networkError);
        telemetry.update();
    }

    private void drive(double leftPower, double rightPower) {
        leftMotor.setPower(leftPower);
        rightMotor.setPower(rightPower);
    }

    /** Drives forward or backward, using the IMU to hold the heading. */
    private void driveStraight(double power, double targetHeading) {
        double error = AngleUnit.normalizeDegrees(targetHeading - yaw());
        double correction = Range.clip(error * HEADING_GAIN, -MAX_CORRECTION, MAX_CORRECTION);
        drive(power - correction, power + correction);
    }

    /** Alternates between +1 and -1. The first step is half as long, so the dance stays centered. */
    private int danceSign(long t, long stepMs) {
        return ((t + stepMs / 2) / stepMs) % 2 == 0 ? 1 : -1;
    }

    private double yaw() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }
}