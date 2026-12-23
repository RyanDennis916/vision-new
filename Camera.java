package frc.robot.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.OptionalDouble;

public class Camera implements Sendable {
    // Read results from PV Camera with the configured nickname
    private final PhotonCamera camera;
    private final PhotonPoseEstimator poseEstimator;
    // Upper bound on best target's pose ambiguity
    private final double maxPoseAmbiguity;

    /** A vision measurement with all metadata needed for trust computation. */
    public record VisionMeasurement(
            String cameraName,
            Pose2d pose,
            double captureTimestampSeconds,
            double averageTagDistanceMeters,
            double bestTargetAmbiguity,
            int tagCount) {}

    /**
     * One pose estimator is made per fixed mount. 
     * Create a new Camera representing a physical vision camera on the robot.
     *
     * @param cameraName The name of the camera as configured in PhotonVision
     * @param fieldLayout AprilTag pos in the given field frame
     * @param robotToCameraTransform The transform from the robot's origin to the camera
     * @param maxPoseAmbiguity Ambiguity cutoff
     * 
     */
    public Camera(String cameraName, AprilTagFieldLayout fieldLayout, Transform3d robotToCameraTransform, double maxPoseAmbiguity){
        Objects.requireNonNull(cameraName, "cameraName");
        Objects.requireNonNull(fieldLayout, "fieldLayout");
        Objects.requireNonNull(robotToCameraTransform, "robotToCamera");

        if (cameraName.isBlank()) {
            throw new IllegalArgumentException("Camera nickname must not be blank");
        }
        if (!Double.isFinite(maxPoseAmbiguity)
                || maxPoseAmbiguity < 0.0
                || maxPoseAmbiguity > 1.0) {
            throw new IllegalArgumentException("Maximum pose ambiguity must be in [0, 1]");
        }

        this.camera = new PhotonCamera(cameraName);
        this.poseEstimator = new PhotonPoseEstimator(fieldLayout, robotToCameraTransform);
        this.maxPoseAmbiguity = maxPoseAmbiguity;
    }

    /**
     * Updates the camera and returns vision measurements from the latest unread results. Should be
     * called periodically.
     *
     * @return The latest vision measurements, including distance, ambiguity, and target count
     */
    public List<VisionMeasurement> poll() {
        List<VisionMeasurement> measurements = new ArrayList<>();

        for (PhotonPipelineResult frame : camera.getAllUnreadResults()) {
            if (!shouldUseResult(frame)) {
                continue;
            }

            Optional<EstimatedRobotPose> result =
                    poseEstimator.estimateAverageBestTargetsPose(frame);
            if (result.isEmpty()) {
                continue;
            }

            EstimatedRobotPose estimate = result.get();
            OptionalDouble averageDistance = estimate.targetsUsed.stream()
                    .mapToDouble(target ->
                            target.getBestCameraToTarget().getTranslation().getNorm())
                    .average();
            if (averageDistance.isEmpty()) {
                continue;
            }

            measurements.add(new VisionMeasurement(
                    camera.getName(),
                    estimate.estimatedPose.toPose2d(),
                    estimate.timestampSeconds,
                    averageDistance.getAsDouble(),
                    frame.getBestTarget().getPoseAmbiguity(),
                    estimate.targetsUsed.size()));
        }

        return measurements;
    }


    /**
     * Decides whether to use the given pipeline result for pose estimation.
     *
     * @param result the pipeline result to evaluate
     * @return true if the result should be used, false otherwise
     */
    public boolean shouldUseResult(PhotonPipelineResult result) {
        return result.hasTargets()
                && result.getBestTarget().getPoseAmbiguity() < VisionConst.MAX_AMBIGUITY;
    }

    public String getName() {
        return camera.getName();
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        builder.addBooleanProperty("connected", camera::isConnected, null);
    }
}
