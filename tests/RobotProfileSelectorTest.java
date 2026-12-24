package frc.robot.vision;

import java.util.List;
import java.util.Map;

public final class RobotProfileSelectorTest {
    private record Mount(String name, double forwardMeters) {}

    private record Profile(String drivebase, List<Mount> cameras) {}

    public static void main(String[] args) {
        Profile practice = new Profile("practice-swerve", List.of(new Mount("Front", 0.30)));
        Profile competition = new Profile(
                "competition-swerve", List.of(new Mount("Front", 0.50), new Mount("Rear", -0.40)));
        Map<String, Profile> profiles = Map.of("practice", practice, "competition", competition);

        checkProfile(profiles, "practice", practice);
        checkProfile(profiles, "competition", competition);
        checkRejected(profiles, "unknown", "No profile configured for robot ID: unknown");
        checkRejected(profiles, " ", "Robot ID must not be blank");
        checkRejected(profiles, null, "Robot ID must not be blank");
        System.out.println("RobotProfileSelectorTest passed");
    }

    private static void checkProfile(Map<String, Profile> profiles, String id, Profile expected) {
        Profile actual = RobotProfileSelector.select(id, profiles);
        if (actual != expected) {
            throw new AssertionError("Selected the wrong drivebase and camera profile for " + id);
        }
    }

    private static void checkRejected(Map<String, Profile> profiles, String id, String message) {
        try {
            RobotProfileSelector.select(id, profiles);
        } catch (IllegalArgumentException error) {
            if (!message.equals(error.getMessage())) {
                throw new AssertionError("Unexpected rejection message", error);
            }
            return;
        }
        throw new AssertionError("Expected the selector to reject robot ID: " + id);
    }
}
