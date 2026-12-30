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
import org.photonvision.targeting.PhotonTrackedTarget;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.function.Function;

public class Camera implements Sendable {
    // Read results from PV Camera with the configured nickname
    private final PhotonCamera camera;
    private final PhotonPoseEstimator poseEstimator;
    // Upper bound on pose ambiguity for single-tag estimates
    private final double maxPoseAmbiguity;
    private boolean latestFrameHasTargets = false;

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
            latestFrameHasTargets = frame.hasTargets();
            toMeasurement(
                            camera.getName(),
                            frame,
                            maxPoseAmbiguity,
                            poseEstimator::estimateCoprocMultiTagPose,
                            poseEstimator::estimateLowestAmbiguityPose)
                    .ifPresent(measurements::add);
        }

        return measurements;
    }

    /**
     * Converts one frame into a measurement, preferring MultiTag and falling back to the least
     * ambiguous single tag. The estimators are parameters so this can be tested without a robot.
     *
     * <p>The ambiguity cutoff applies only to the single-tag fallback. PhotonVision reports an
     * ambiguity of -1 for tags solved by MultiTag, so applying it first would drop those frames.
     */
    static Optional<VisionMeasurement> toMeasurement(
            String cameraName,
            PhotonPipelineResult frame,
            double maxPoseAmbiguity,
            Function<PhotonPipelineResult, Optional<EstimatedRobotPose>> multiTagEstimator,
            Function<PhotonPipelineResult, Optional<EstimatedRobotPose>> singleTagEstimator) {
        Optional<EstimatedRobotPose> multiTagPose = multiTagEstimator.apply(frame);
        if (multiTagPose.isPresent() && frame.getMultiTagResult().isPresent()) {
            List<Short> usedIds = frame.getMultiTagResult().get().fiducialIDsUsed;
            OptionalDouble averageDistance = frame.getTargets().stream()
                    .filter(target -> usedIds.contains((short) target.getFiducialId()))
                    .mapToDouble(Camera::distanceMeters)
                    .average();
            if (averageDistance.isPresent()) {
                return Optional.of(new VisionMeasurement(
                        cameraName,
                        multiTagPose.get().estimatedPose.toPose2d(),
                        multiTagPose.get().timestampSeconds,
                        averageDistance.getAsDouble(),
                        0.0, // MultiTag has no tag-flip ambiguity
                        usedIds.size()));
            }
        }

        // Negative ambiguity means PhotonVision could not compute it
        Optional<PhotonTrackedTarget> bestTag = frame.getTargets().stream()
                .filter(target -> target.getPoseAmbiguity() >= 0.0)
                .min(Comparator.comparingDouble(PhotonTrackedTarget::getPoseAmbiguity))
                .filter(target -> target.getPoseAmbiguity() < maxPoseAmbiguity);
        if (bestTag.isEmpty()) {
            return Optional.empty();
        }

        // The estimate lists every visible tag as used, but its pose comes from only this one.
        // Reporting more than one would give it the trust of a MultiTag solution.
        return singleTagEstimator.apply(frame)
                .map(estimate -> new VisionMeasurement(
                        cameraName,
                        estimate.estimatedPose.toPose2d(),
                        estimate.timestampSeconds,
                        distanceMeters(bestTag.get()),
                        bestTag.get().getPoseAmbiguity(),
                        1));
    }

    private static double distanceMeters(PhotonTrackedTarget target) {
        return target.getBestCameraToTarget().getTranslation().getNorm();
    }

    /** Replaces the tag positions used by the single-tag fallback. */
    void setFieldLayout(AprilTagFieldLayout fieldLayout) {
        poseEstimator.setFieldTags(fieldLayout);
    }

    /** Whether the camera is connected and saw any tag in its latest frame, even a rejected one. */
    public boolean hasTargets() {
        return latestFrameHasTargets && camera.isConnected();
    }

    public String getName() {
        return camera.getName();
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        builder.addBooleanProperty("connected", camera::isConnected, null);
        builder.addBooleanProperty("hasTargets", this::hasTargets, null);
    }
}
