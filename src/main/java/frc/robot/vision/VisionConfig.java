package frc.robot.vision;

import static edu.wpi.first.math.util.Units.inchesToMeters;
import static java.lang.Math.toRadians;

import com.fasterxml.jackson.core.JsonProcessingException;
import com.fasterxml.jackson.databind.DeserializationFeature;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.Filesystem;

import frc.robot.vision.VisionSubsystem.CameraConfig;

import java.io.IOException;
import java.io.Reader;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.NoSuchFileException;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

public final class VisionConfig {
    private static final ObjectMapper JSON = new ObjectMapper()
            .enable(DeserializationFeature.FAIL_ON_TRAILING_TOKENS)
            .enable(DeserializationFeature.FAIL_ON_READING_DUP_TREE_KEY);

    private VisionConfig() {}

    public static List<CameraConfig> load() {
        return load(Filesystem.getDeployDirectory().toPath().resolve("vision.json"));
    }

    public static List<CameraConfig> load(Path file) {
        JsonNode root;
        try (Reader reader = Files.newBufferedReader(file, StandardCharsets.UTF_8)) {
            root = JSON.readTree(reader);
        } catch (NoSuchFileException error) {
            throw new IllegalStateException(
                    "Vision configuration file not found: " + file.toAbsolutePath(), error);
        } catch (JsonProcessingException error) {
            throw new IllegalStateException(
                    "Invalid JSON in vision configuration " + file.toAbsolutePath() + ": "
                            + error.getMessage(),
                    error);
        } catch (IOException error) {
            throw new IllegalStateException(
                    "Could not read vision configuration " + file.toAbsolutePath() + ": "
                            + error.getMessage(),
                    error);
        }

        if (root == null || !root.isObject()) {
            throw invalid(file, "Expected a JSON object");
        }
        JsonNode cameras = root.path("cameras");
        if (!cameras.isArray()) {
            throw invalid(file, "cameras must be an array");
        }

        List<CameraConfig> configs = new ArrayList<>(cameras.size());
        Set<String> names = new HashSet<>();
        for (int i = 0; i < cameras.size(); i++) {
            JsonNode camera = cameras.get(i);
            String entry = "cameras[" + i + "]";
            if (!camera.isObject()) {
                throw invalid(file, entry + " must be an object");
            }
            String name = camera.path("name").textValue();
            if (name == null || name.isBlank()) {
                throw invalid(file, entry + ".name must be a nonblank string");
            }
            if (!names.add(name)) {
                throw invalid(file, entry + ".name duplicates camera name \"" + name + "\"");
            }

            Translation3d translation = new Translation3d(
                    inchesToMeters(number(file, camera, entry, "forwardInches")),
                    inchesToMeters(number(file, camera, entry, "leftInches")),
                    inchesToMeters(number(file, camera, entry, "upInches")));
            Rotation3d rotation = new Rotation3d(
                    toRadians(number(file, camera, entry, "rollDeg")),
                    toRadians(number(file, camera, entry, "pitchDeg")),
                    toRadians(number(file, camera, entry, "yawDeg")));
            configs.add(new CameraConfig(name, new Transform3d(translation, rotation)));
        }
        return List.copyOf(configs);
    }

    private static double number(Path file, JsonNode camera, String entry, String field) {
        JsonNode value = camera.path(field);
        if (!value.isNumber() || !Double.isFinite(value.doubleValue())) {
            throw invalid(file, entry + "." + field + " must be a finite number");
        }
        return value.doubleValue();
    }

    private static IllegalStateException invalid(Path file, String message) {
        return new IllegalStateException(
                "Invalid vision configuration " + file.toAbsolutePath() + ": " + message);
    }
}
