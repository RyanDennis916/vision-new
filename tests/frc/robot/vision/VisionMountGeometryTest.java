package frc.robot.vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;

import java.util.List;
import java.util.Map;

public final class VisionMountGeometryTest {
    private static final double TOLERANCE = 1e-9;

    public static void main(String[] args) {
        Rotation3d forward = new Rotation3d();
        Rotation3d facingLeft = new Rotation3d(0.0, 0.0, Math.PI / 2.0);
        Map<String, List<VisionSubsystem.CameraConfig>> profiles = Map.of(
                "practice", List.of(new VisionSubsystem.CameraConfig(
                        "Front", new Transform3d(new Translation3d(0.30, 0.0, 0.60), forward))),
                "competition", List.of(new VisionSubsystem.CameraConfig(
                        "Left", new Transform3d(new Translation3d(0.50, 0.20, 0.50), facingLeft))));

        Pose3d expectedRobotPose = new Pose3d(4.0, 2.0, 0.0, forward);
        Pose3d fieldTagPose = new Pose3d(6.0, 4.0, 1.0, forward);
        checkPose(profiles, "practice", new Pose3d(4.30, 2.0, 0.60, forward),
                fieldTagPose, expectedRobotPose);
        checkPose(profiles, "competition", new Pose3d(4.50, 2.20, 0.50, facingLeft),
                fieldTagPose, expectedRobotPose);
        System.out.println("VisionMountGeometryTest passed");
    }

    private static void checkPose(
            Map<String, List<VisionSubsystem.CameraConfig>> profiles,
            String id,
            Pose3d simulatedCameraPose,
            Pose3d fieldTagPose,
            Pose3d expectedRobotPose) {
        Transform3d cameraToTag = new Transform3d(simulatedCameraPose, fieldTagPose);
        Transform3d robotToCamera = RobotProfileSelector.select(id, profiles).get(0).robotToCamera();
        Pose3d estimatedRobotPose = fieldTagPose.transformBy(cameraToTag.inverse())
                .transformBy(robotToCamera.inverse());
        double positionError = estimatedRobotPose.getTranslation()
                .getDistance(expectedRobotPose.getTranslation());
        double rotationError = estimatedRobotPose.getRotation()
                .minus(expectedRobotPose.getRotation()).getAngle();

        if (positionError > TOLERANCE || Math.abs(rotationError) > TOLERANCE) {
            throw new AssertionError("Wrong robot pose for " + id + ": " + estimatedRobotPose);
        }
    }
}
