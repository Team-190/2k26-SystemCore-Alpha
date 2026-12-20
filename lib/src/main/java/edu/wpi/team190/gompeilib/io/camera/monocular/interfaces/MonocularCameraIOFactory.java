package edu.wpi.team190.gompeilib.io.camera.monocular.interfaces;

import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;

/** Builds the {@link MonocularCameraIO} for one camera from its config. */
@FunctionalInterface
public interface MonocularCameraIOFactory {
  /**
   * Builds a camera.
   *
   * @param config the camera's config
   * @return the camera
   */
  MonocularCameraIO create(MonocularCameraConfig config);
}
