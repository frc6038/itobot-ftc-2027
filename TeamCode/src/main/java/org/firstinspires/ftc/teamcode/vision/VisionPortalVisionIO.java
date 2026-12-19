package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/** FTC SDK 12 VisionPortal adapter supporting both singleton and cluster BIOBUZZ detections. */
public final class VisionPortalVisionIO implements VisionSystem {
    private static final double INCHES_TO_METERS = 0.0254;
    private final AprilTagProcessor aprilTagProcessor;
    private final VisionPortal visionPortal;
    private final WebcamName webcam;

    public VisionPortal.CameraState cameraState() { return visionPortal.getCameraState(); }
    public float fps() { return visionPortal.getFps(); }
    public boolean attached() { return webcam.isAttached(); }

    public boolean streaming() {
        return visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING;
    }

    public VisionPortalVisionIO(HardwareMap hardwareMap) {
        this(hardwareMap, RobotConfig.Vision.CAMERA_NAME);
    }

    public VisionPortalVisionIO(HardwareMap hardwareMap, String cameraName) {
        this(hardwareMap, cameraName, null);
    }

    /** Cross can monitor every processed frame independently of tag visibility. */
    public VisionPortalVisionIO(HardwareMap hardwareMap, String cameraName, VisionProcessor monitor) {
        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES).build();
        webcam = hardwareMap.get(WebcamName.class, cameraName);
        VisionPortal.Builder builder = new VisionPortal.Builder()
                .setCamera(webcam).addProcessor(aprilTagProcessor);
        if (monitor != null) builder.enableLiveView(false).addProcessor(monitor);
        visionPortal = builder.build();
    }

    @Override
    public TargetObservation getLatestTarget() {
        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        for (AprilTagDetection detection : detections) {
            if (detection == null || detection.ftcPose == null) {
                continue;
            }
            // Target-relative only: never convert tag pose into a field-absolute robot pose.
            return observation(detection, identityOf(detection));
        }
        return TargetObservation.NONE;
    }

    /** BIOBUZZ scoring selection, for an upright camera facing the launch direction. */
    public TargetObservation getScorableTarget(String alliance, long nowNanos) {
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING)
            return TargetObservation.NONE;
        return select(aprilTagProcessor.getDetections(), alliance, nowNanos);
    }

    static TargetObservation select(List<AprilTagDetection> detections, String alliance, long nowNanos) {
        if (!"RED".equals(alliance) && !"BLUE".equals(alliance)) {
            return TargetObservation.NONE;
        }
        TargetObservation best = TargetObservation.NONE;
        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection) || detection.ftcPose == null) {
                continue;
            }
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata == null || cluster.metadata.name == null) {
                continue;
            }
            String name = cluster.metadata.name;
            if (!(name.equals(alliance + " SCORING") || name.equals(alliance + " AUDIENCE"))
                    || cluster.percentClusterFound <= 0 || cluster.percentClusterFound > 100
                    || detection.distanceUnit != DistanceUnit.INCH || detection.frameAcquisitionNanoTime <= 0
                    || !Double.isFinite(detection.ftcPose.x + detection.ftcPose.y + detection.ftcPose.z)
                    || detection.ftcPose.y <= 0 || !Double.isFinite(detection.ftcPose.yaw)
                    || !Double.isFinite(detection.ftcPose.pitch) || !Double.isFinite(detection.ftcPose.elevation)
                    || Math.abs(detection.ftcPose.bearing) >= 90
                    || !Double.isFinite(detection.ftcPose.roll)
                    || Math.abs(detection.ftcPose.roll) >= 90.0
                    || !Double.isFinite(detection.ftcPose.range) || detection.ftcPose.range <= 0.0
                    || !Double.isFinite(detection.ftcPose.bearing)) {
                continue;
            }
            TargetObservation candidate = observation(detection, name);
            if (!candidate.isFresh(nowNanos, RobotConfig.Vision.MAX_TARGET_AGE_NANOS)) continue;
            // A single HIVE cannot have two upward cells. Do not guess during a tip.
            if (best.visible) return TargetObservation.NONE;
            best = candidate;
        }
        return best;
    }

    private static TargetObservation observation(AprilTagDetection detection, String name) {
        AprilTagPoseFtc p = detection.ftcPose;
        double coverage = detection instanceof AprilTagClusterDetection
                ? ((AprilTagClusterDetection) detection).percentClusterFound : Double.NaN;
        // Preserve SDK range, bearing and yaw for existing TeleOp and scoring consumers.
        return TargetObservation.camera(name, p.range * INCHES_TO_METERS,
                Math.toRadians(p.bearing), Math.toRadians(p.yaw), detection.frameAcquisitionNanoTime,
                coverage, p.x * INCHES_TO_METERS, p.y * INCHES_TO_METERS, p.z * INCHES_TO_METERS,
                Math.toRadians(p.elevation));
    }

    private static String identityOf(AprilTagDetection detection) {
        if (detection instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
            return single.metadata == null ? "tag-" + single.id : single.metadata.name;
        }
        if (detection instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            return cluster.metadata == null ? "cluster" : cluster.metadata.name;
        }
        return "unknown";
    }

    @Override
    public void close() {
        visionPortal.close();
    }
}
