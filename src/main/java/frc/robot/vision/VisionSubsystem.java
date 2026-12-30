package frc.robot.vision;

import com.fasterxml.jackson.core.JsonProcessingException;
import com.fasterxml.jackson.databind.ObjectMapper;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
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

    /**
     * Lets the drive team switch between this game's field layouts, starting from vision.json
     */
    private final SendableChooser<AprilTagFieldLayout> fieldChooser = new SendableChooser<>();

    /**
     * Sends the layout to PhotonVision, which solves MultiTag with its own copy. PhotonVision 2026
     * reads this topic but PhotonLib has no API for it, so recheck the name when upgrading.
     */
    private final StringPublisher coprocessorLayoutPublisher = NetworkTableInstance.getDefault()
            .getStringTopic("/photonvision/apriltag_field_layout")
            .publish();

    private AprilTagFieldLayout activeLayout;

    public VisionSubsystem(
            double maxPoseAmbiguity,
            VisionMeasurementConsumer addVisionMeasurement) {
        this(VisionConfig.load(), maxPoseAmbiguity, addVisionMeasurement);
    }

    /**
     * Creates a Camera for each configured mount using the same field layout and ambiguity cutoff,
     * and publishes the field layout chooser.
     */
    public VisionSubsystem(
            VisionConfig config,
            double maxPoseAmbiguity,
            VisionMeasurementConsumer addVisionMeasurement) {
        this.addVisionMeasurement =
                Objects.requireNonNull(addVisionMeasurement, "addVisionMeasurement");
        List<CameraConfig> configs = config.cameras();
        Set<String> nicknames = new HashSet<>();
        for (CameraConfig camera : configs) {
            if (!nicknames.add(camera.nickname())) {
                throw new IllegalArgumentException("Duplicate camera nickname: " + camera.nickname());
            }
        }

        AprilTagFieldLayout configuredLayout = AprilTagFieldLayout.loadField(config.field());
        fieldChooser.setDefaultOption(config.field().name(), configuredLayout);
        for (AprilTagFields variant : config.fieldVariants()) {
            if (variant != config.field()) {
                fieldChooser.addOption(variant.name(), AprilTagFieldLayout.loadField(variant));
            }
        }

        this.cameras = configs.stream()
                .map(camera -> new Camera(
                        camera.nickname(),
                        configuredLayout,
                        camera.robotToCamera(),
                        maxPoseAmbiguity))
                .toList();
        useFieldLayout(configuredLayout);
        SmartDashboard.putData("Vision/Field Layout", fieldChooser);
    }

    /**
     * Applies one layout to both the robot's estimators and PhotonVision so that they always agree
     */
    private void useFieldLayout(AprilTagFieldLayout layout) {
        String json;
        try {
            json = new ObjectMapper().writeValueAsString(layout);
        } catch (JsonProcessingException error) {
            throw new IllegalStateException("Could not serialize the field layout", error);
        }
        coprocessorLayoutPublisher.set(json);
        for (Camera camera : cameras) {
            camera.setFieldLayout(layout);
        }
        activeLayout = layout;
    }

    /**
     * Applies any field layout change, then polls each camera once per scheduler cycle
     */
    @Override
    public void periodic() {
        AprilTagFieldLayout selectedLayout = fieldChooser.getSelected();
        if (selectedLayout != null && selectedLayout != activeLayout) {
            useFieldLayout(selectedLayout);
        }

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
