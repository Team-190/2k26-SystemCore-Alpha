package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import lombok.Builder;
import lombok.NonNull;

/** One camera {@link Vision} localizes with. */
@Builder(setterPrefix = "with", toBuilder = true)
public class VisionCameraConfig {
  /** The camera. */
  @NonNull public final MonocularCameraConfig camera;

  /** How much its poses are trusted. */
  @NonNull public final VisionStdDevs stdDevs;
}
