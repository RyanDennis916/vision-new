package frc.robot.vision;

import edu.wpi.first.math.geometry.Transform3d;

import frc.robot.vision.VisionSubsystem.CameraConfig;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

public final class VisionConfigTest {
    private static final String CAMERA = """
            {
              "name": "Front",
              "forwardInches": 20,
              "leftInches": -10,
              "upInches": 7.5,
              "rollDeg": 10,
              "pitchDeg": -20,
              "yawDeg": 30
            }
            """;

    public static void main(String[] args) throws IOException {
        Path directory = Files.createTempDirectory("vision-config-test");
        Path file = directory.resolve("vision.json");
        try {
            checkInvalid(file, "Vision configuration file not found");
            checkValidConfigs(file);
            checkInvalidConfigs(file);
        } finally {
            Files.deleteIfExists(file);
            Files.delete(directory);
        }
        System.out.println("VisionConfigTest passed");
    }

    private static void checkValidConfigs(Path file) throws IOException {
        Files.writeString(file, wrap(CAMERA));
        List<CameraConfig> configs = VisionConfig.load(file);
        if (configs.size() != 1 || !"Front".equals(configs.get(0).nickname())) {
            throw new AssertionError("Expected one Front camera");
        }

        Transform3d mount = configs.get(0).robotToCamera();
        assertNear(0.508, mount.getX(), "forward");
        assertNear(-0.254, mount.getY(), "left");
        assertNear(0.1905, mount.getZ(), "up");
        assertNear(Math.PI / 18.0, mount.getRotation().getX(), "roll");
        assertNear(-Math.PI / 9.0, mount.getRotation().getY(), "pitch");
        assertNear(Math.PI / 6.0, mount.getRotation().getZ(), "yaw");

        Files.writeString(file, wrap(""));
        if (!VisionConfig.load(file).isEmpty()) {
            throw new AssertionError("Expected an empty camera array to load zero cameras");
        }

        List<String> deployedNames = VisionConfig.load(Path.of("src/main/deploy/vision.json"))
                .stream()
                .map(CameraConfig::nickname)
                .toList();
        if (!deployedNames.equals(List.of("Intake", "Back", "Right"))) {
            throw new AssertionError("Unexpected deploy camera order: " + deployedNames);
        }
    }

    private static void checkInvalidConfigs(Path file) throws IOException {
        checkInvalidJson(file, "{", "Invalid JSON");
        checkInvalidJson(file, wrap(CAMERA) + "{}", "Invalid JSON");
        checkInvalidJson(file, "[]", "Expected a JSON object");
        checkInvalidJson(file, "{}", "cameras must be an array");
        checkInvalidJson(file, wrap("null"), "cameras[0] must be an object");
        checkInvalidJson(file, wrap(CAMERA.replace("\"Front\"", "\" \"")), "cameras[0].name");
        checkInvalidJson(file, wrap(CAMERA + "," + CAMERA), "cameras[1].name duplicates camera name");
        checkInvalidJson(file, wrap(CAMERA.replace("\"leftInches\": -10,", "")),
                "cameras[0].leftInches must be a finite number");
        checkInvalidJson(file, wrap(CAMERA.replace("\"yawDeg\": 30", "\"yawDeg\": \"30\"")),
                "cameras[0].yawDeg must be a finite number");
        checkInvalidJson(file, wrap(CAMERA.replace("\"yawDeg\": 30", "\"yawDeg\": null")),
                "cameras[0].yawDeg must be a finite number");
        checkInvalidJson(file, wrap(CAMERA.replace("\"yawDeg\": 30", "\"yawDeg\": 1e309")),
                "cameras[0].yawDeg must be a finite number");
        checkInvalidJson(file, wrap(CAMERA.replace("\"yawDeg\": 30", "\"yawDeg\": 30, \"yawDeg\": 45")),
                "Invalid JSON");
    }

    private static String wrap(String cameras) {
        return "{\"cameras\": [" + cameras + "]}";
    }

    private static void checkInvalidJson(Path file, String content, String expected) throws IOException {
        Files.writeString(file, content);
        checkInvalid(file, expected);
    }

    private static void checkInvalid(Path file, String expected) {
        try {
            VisionConfig.load(file);
        } catch (IllegalStateException error) {
            String message = error.getMessage();
            if (!message.contains(file.toAbsolutePath().toString()) || !message.contains(expected)) {
                throw new AssertionError("Unexpected configuration error: " + message, error);
            }
            return;
        }
        throw new AssertionError("Expected a configuration error mentioning " + expected);
    }

    private static void assertNear(double expected, double actual, String quantity) {
        if (!(Math.abs(expected - actual) < 1e-9)) {
            throw new AssertionError(quantity + ": expected " + expected + ", got " + actual);
        }
    }
}
