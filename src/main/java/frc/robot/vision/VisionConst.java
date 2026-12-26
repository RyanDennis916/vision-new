package frc.robot.vision;

import edu.wpi.first.apriltag.AprilTagFields;

public final class VisionConst {

    public static final AprilTagFields APRIL_TAG_FIELD = AprilTagFields.k2026RebuiltWelded; // Replace with season-specific field

    /** The maximum ambiguity (of "tag flipping") allowable to accept a pipeline result */
    public static final double MAX_AMBIGUITY = 0.2;
}
