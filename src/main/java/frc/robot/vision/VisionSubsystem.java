package frc.robot.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.HashSet;
import java.util.List;
import java.util.Objects;
import java.util.Set;

/**
 * Creates one camera per configuration and forwards new pose measurements to the dt
 */
public class VisionSubsystem extends SubsystemBase {
    /**
     * The PhotonVision nickname and fixed mount geometry for one camera.
     * @param nickname exact camera nickname in PhotonVision
     * @param robotToCamera transform from the drivetrain's robot origin to the camera
     */
    public record CameraConfig(String nickname, Transform3d robotToCamera) {
        public CameraConfig {
            Objects.requireNonNull(nickname, "nickname");
            Objects.requireNonNull(robotToCamera, "robotToCamera");
            if (nickname.isBlank()) {
                throw new IllegalArgumentException("Camera nickname must not be blank");
            }
        }
    }

    /**
     * Accepts a field-relative pose with its capture timestamp and tag quality data
     */
    @FunctionalInterface
    public interface VisionMeasurementConsumer {
        /**
         * Forwards the capture timestamp in seconds without replacing it with the polling time
         */
        void accept(
                Pose2d pose,
                double timestampSeconds,
                double distanceMeters,
                double ambiguity,
                int numTargets);
    }

    /**
     * Camera instances built from the robot's mount configuration
     */
    private final List<Camera> cameras;

    /**
     * Call the drivetrain estimator
     */
    private final VisionMeasurementConsumer addVisionMeasurement;

    public VisionSubsystem(
            AprilTagFieldLayout fieldLayout,
            double maxPoseAmbiguity,
            VisionMeasurementConsumer addVisionMeasurement) {
        this(VisionConfig.load(), fieldLayout, maxPoseAmbiguity, addVisionMeasurement);
    }

    /**
     * Creates a Camera for each configured mount using the same field layout and ambiguity cutoff.
     */
    public VisionSubsystem(
            List<CameraConfig> cameraConfigs,
            AprilTagFieldLayout fieldLayout,
            double maxPoseAmbiguity,
            VisionMeasurementConsumer addVisionMeasurement) {
        this.addVisionMeasurement =
                Objects.requireNonNull(addVisionMeasurement, "addVisionMeasurement");
        List<CameraConfig> configs = List.copyOf(cameraConfigs);
        Set<String> nicknames = new HashSet<>();
        for (CameraConfig config : configs) {
            if (!nicknames.add(config.nickname())) {
                throw new IllegalArgumentException("Duplicate camera nickname: " + config.nickname());
            }
        }
        this.cameras = configs.stream()
                .map(config -> new Camera(
                        config.nickname(),
                        fieldLayout,
                        config.robotToCamera(),
                        maxPoseAmbiguity))
                .toList();
    }

    /**
     * Polls each camera once per scheduler cycle
     */
    @Override
    public void periodic() {
        for (Camera camera : cameras) {
            for (Camera.VisionMeasurement measurement : camera.poll()) {
                addVisionMeasurement.accept(
                        measurement.pose(),
                        measurement.captureTimestampSeconds(),
                        measurement.averageTagDistanceMeters(),
                        measurement.bestTargetAmbiguity(),
                        measurement.tagCount());
            }
        }
    }
    
    @Override
    public void initSendable(SendableBuilder builder) {
        for (Camera camera : cameras) {
            SmartDashboard.putData("Vision/" + camera.getName(), camera);
        }
    }
}
