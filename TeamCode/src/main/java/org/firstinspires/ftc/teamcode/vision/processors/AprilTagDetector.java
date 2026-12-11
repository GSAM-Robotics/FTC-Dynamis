package org.firstinspires.ftc.teamcode.vision.processors;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

public class AprilTagDetector {

    public static class Target {
        public final String name;
        public final double range;
        public final double bearing;
        public final double yaw;

        Target(String name, double range, double bearing, double yaw) {
            this.name = name;
            this.range = range;
            this.bearing = bearing;
            this.yaw = yaw;
        }
    }

    private final AprilTagProcessor processor;

    public AprilTagDetector() {
        processor = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();

        processor.setDecimation(2);
    }

    public AprilTagProcessor getProcessor() {
        return processor;
    }

    public AprilTagClusterDetection scorable(String wanted) {
        for (AprilTagDetection d : processor.getDetections()) {
            if (!(d instanceof AprilTagClusterDetection) || d.ftcPose == null) continue;
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) d;
            long age = System.nanoTime() - d.frameAcquisitionNanoTime;
            if (wanted.equals(cluster.metadata.shortName) && cluster.percentClusterFound >= 75
                    && Math.abs(d.ftcPose.roll) < 60 && age >= 0 && age < 200000000L)
                return cluster;
        }
        return null;
    }

    public List<String> getVisibleNames() {
        List<String> names = new ArrayList<>();
        for (AprilTagDetection d : processor.getDetections()) {
            if (d instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                names.add("cluster " + c.metadata.shortName + " (" + c.percentClusterFound + "%)");
            } else {
                AprilTagSingleDetection s = (AprilTagSingleDetection) d;
                names.add("tag " + s.id);
            }
        }
        return names;
    }

    public Target getAllianceTarget(boolean isBlue) {
        Target best = null;

        for (AprilTagDetection d : processor.getDetections()) {
            if (d.ftcPose == null) continue;

            String name;
            boolean ours;

            if (d instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                name = c.metadata.shortName;
                ours = clusterIsAlliance(name, isBlue);
            } else {
                AprilTagSingleDetection s = (AprilTagSingleDetection) d;
                if (s.metadata == null) continue;
                name = "tag " + s.id;
                ours = idIsAlliance(s.id, isBlue);
            }

            if (!ours) continue;

            if (best == null || d.ftcPose.range < best.range) {
                best = new Target(name, d.ftcPose.range, d.ftcPose.bearing, d.ftcPose.yaw);
            }
        }
        return best;
    }

    private static boolean idIsAlliance(int id, boolean isBlue) {
        boolean red = id >= 30 && id <= 37;
        boolean blue = id >= 38 && id <= 45;
        return isBlue ? blue : red;
    }

    /*
     * CONFERIR: nao tive acesso aos nomes exatos dos clusters da BIOBUZZ no SDK.
     * Aqui assumimos que o shortName contem "red" ou "blue".
     * Rode o MainAutonomous no init com a camera virada para o HIVE e veja os
     * nomes na telemetria; se forem diferentes, troque a regra abaixo.
     */
    private static boolean clusterIsAlliance(String shortName, boolean isBlue) {
        if (shortName == null) return false;
        String n = shortName.toLowerCase();
        return isBlue ? n.contains("blue") : n.contains("red");
    }
}