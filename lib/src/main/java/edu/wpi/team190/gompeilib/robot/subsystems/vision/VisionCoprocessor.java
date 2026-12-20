package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import edu.wpi.team190.gompeilib.io.camera.coprocessor.inputs.CoprocessorTelemetry;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.inputs.CoprocessorTelemetryAutoLogged;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces.CoprocessorIO;
import edu.wpi.team190.gompeilib.logging.Trace;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import org.littletonrobotics.junction.Logger;
import org.wpilib.util.Alert;

/**
 * A coprocessor {@link Vision} localizes with, and the cameras it runs. The coprocessor is read and
 * logged once a cycle however many cameras it runs, under {@code Vision/Coprocessors/<name>}.
 */
public class VisionCoprocessor {
  // Alert ids are unique per process, so a coprocessor rebuilt with the same name (e.g. in tests)
  // reuses its existing alert instead of allocating a duplicate.
  private static final Map<String, Alert> alerts = new ConcurrentHashMap<>();

  private final VisionCoprocessorConfig config;
  private final CoprocessorIO io;
  private final CoprocessorTelemetryAutoLogged telemetry = new CoprocessorTelemetryAutoLogged();
  private final List<VisionCamera> cameras;
  private final String aKitTopic;
  private final Alert disconnectedAlert;

  /**
   * Builds a coprocessor and its cameras.
   *
   * @param config the coprocessor and its cameras
   * @param hardware how to build them
   * @throws IllegalArgumentException if the config has no cameras or repeats a camera name
   */
  public VisionCoprocessor(VisionCoprocessorConfig config, VisionCoprocessorHardware hardware) {
    this(config, hardware.coprocessor().create(config.coprocessor), buildCameras(config, hardware));
  }

  /**
   * Wraps a coprocessor and cameras already built.
   *
   * @param config the coprocessor and its cameras
   * @param io the coprocessor, built from {@code config.coprocessor}
   * @param cameras the cameras, built from {@code config.cameras} in order
   * @throws IllegalArgumentException if the config has no cameras or repeats a camera name, or the
   *     cameras don't match it
   */
  public VisionCoprocessor(
      VisionCoprocessorConfig config, CoprocessorIO io, List<VisionCamera> cameras) {
    validate(config);
    if (cameras.size() != config.cameras.size()) {
      throw new IllegalArgumentException(
          "Coprocessor "
              + config.coprocessor.name
              + " has "
              + config.cameras.size()
              + " camera configs but "
              + cameras.size()
              + " cameras");
    }
    this.config = config;
    this.io = io;
    this.cameras = List.copyOf(cameras);
    this.aKitTopic = "Vision/Coprocessors/" + config.coprocessor.name;
    String alertId = "VisionCoprocessor" + config.coprocessor.name + "Disconnected";
    this.disconnectedAlert =
        alerts.computeIfAbsent(
            alertId,
            key ->
                new Alert(
                    key,
                    "Disconnected vision coprocessor " + config.coprocessor.name + ".",
                    Alert.Level.HIGH));
  }

  private static List<VisionCamera> buildCameras(
      VisionCoprocessorConfig config, VisionCoprocessorHardware hardware) {
    validate(config);
    List<VisionCamera> built = new ArrayList<>();
    for (VisionCameraConfig camera : config.cameras) {
      built.add(new VisionCamera(camera, hardware.cameras()));
    }
    return built;
  }

  private static void validate(VisionCoprocessorConfig config) {
    String name = config.coprocessor.name;
    if (config.cameras.isEmpty()) {
      throw new IllegalArgumentException("Coprocessor " + name + " runs no cameras");
    }
    Set<String> names = new HashSet<>();
    for (VisionCameraConfig camera : config.cameras) {
      if (!names.add(camera.camera.name)) {
        throw new IllegalArgumentException(
            "Coprocessor " + name + " repeats camera " + camera.camera.name);
      }
    }
  }

  /** Reads and logs the coprocessor, and raises an alert while it's disconnected. */
  @Trace
  public void periodic() {
    io.updateInputs(telemetry);
    Logger.processInputs(aKitTopic, telemetry);
    // From the logged telemetry, so replay raises the alert the robot did
    disconnectedAlert.set(!telemetry.connected);
  }

  /**
   * Gets the config.
   *
   * @return the config
   */
  public VisionCoprocessorConfig getConfig() {
    return config;
  }

  /**
   * Gets the coprocessor's name.
   *
   * @return the name
   */
  public String getName() {
    return config.coprocessor.name;
  }

  /**
   * Gets the cameras the coprocessor runs, in config order.
   *
   * @return the cameras
   */
  public List<VisionCamera> getCameras() {
    return cameras;
  }

  /**
   * Reports whether the disconnect alert is raised, as of the last {@link #periodic}.
   *
   * @return whether it is raised
   */
  boolean isDisconnectedAlertActive() {
    return disconnectedAlert.get();
  }

  /**
   * Gets the coprocessor's telemetry as of the last {@link #periodic}.
   *
   * @return the telemetry
   */
  public CoprocessorTelemetry getTelemetry() {
    return telemetry;
  }
}
