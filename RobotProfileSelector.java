package frc.robot.vision;

import java.util.Map;
import java.util.Objects;

public final class RobotProfileSelector {
    private RobotProfileSelector() {}

    public static <T> T select(String robotId, Map<String, ? extends T> profilesById) {
        Objects.requireNonNull(profilesById, "profilesById");
        if (robotId == null || robotId.isBlank()) {
            throw new IllegalArgumentException("Robot ID must NOT be blank");
        }

        T profile = profilesById.get(robotId);
        if (profile == null) {
            throw new IllegalArgumentException("No profile configured for robot~ ID: " + robotId);
        }
        return profile;
    }
}
