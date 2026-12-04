package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;

public class WebcamTest {

    private final VisionPortal portal;

    public WebcamTest(HardwareMap hardwareMap) {
        portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .build();
    }

    public VisionPortal.CameraState getState() {
        return portal.getCameraState();
    }

    public void close() {
        portal.close();
    }
}