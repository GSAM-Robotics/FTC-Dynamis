package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.vision.processors.AprilTagDetector;
import org.firstinspires.ftc.vision.VisionPortal;

public class VisionSubsystem {

    private final VisionPortal portal;
    private final AprilTagDetector aprilTags;

    public VisionSubsystem(HardwareMap hardwareMap) {
        aprilTags = new AprilTagDetector();

        portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTags.getProcessor())
                .build();
    }

    public AprilTagDetector getAprilTags() {
        return aprilTags;
    }

    public VisionPortal.CameraState getState() {
        return portal.getCameraState();
    }

    public void close() {
        portal.close();
    }
}