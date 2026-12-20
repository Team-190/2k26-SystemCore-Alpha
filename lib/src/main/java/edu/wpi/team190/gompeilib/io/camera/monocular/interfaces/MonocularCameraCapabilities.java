package edu.wpi.team190.gompeilib.io.camera.monocular.interfaces;

import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;

/**
 * What a camera can do beyond reporting frames, so the camera component sends only requests the
 * device runs.
 *
 * @param deployedPipelines whether it runs robot-deployed pipelines ({@link
 *     CameraPipeline.Deployed})
 * @param internalIMU whether it has an IMU of its own, which IMU modes other than {@code EXTERNAL}
 *     use
 * @param rewind whether it keeps a rewind buffer it can save clips from
 * @param throttle whether it can skip frames to run cooler
 */
public record MonocularCameraCapabilities(
    boolean deployedPipelines, boolean internalIMU, boolean rewind, boolean throttle) {
  /** A camera that only reports frames. */
  public static final MonocularCameraCapabilities NONE =
      new MonocularCameraCapabilities(false, false, false, false);
}
