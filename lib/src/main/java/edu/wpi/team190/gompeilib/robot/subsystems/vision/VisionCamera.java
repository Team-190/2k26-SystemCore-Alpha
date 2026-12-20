package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import edu.wpi.team190.gompeilib.io.camera.monocular.MonocularCamera;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraIOFactory;

/** A camera {@link Vision} localizes with, and how much it trusts it. */
public class VisionCamera {
  private final VisionCameraConfig config;
  private final MonocularCamera camera;

  /**
   * Builds a camera.
   *
   * @param config the camera and its standard deviations
   * @param factory how to build the camera's IO
   */
  public VisionCamera(VisionCameraConfig config, MonocularCameraIOFactory factory) {
    this(config, new MonocularCamera(config.camera, factory));
  }

  /**
   * Wraps a camera already built.
   *
   * @param config the camera and its standard deviations
   * @param camera the camera, built from {@code config.camera}
   */
  public VisionCamera(VisionCameraConfig config, MonocularCamera camera) {
    this.config = config;
    this.camera = camera;
  }

  /**
   * Gets the config.
   *
   * @return the config
   */
  public VisionCameraConfig getConfig() {
    return config;
  }

  /**
   * Gets the camera, for pipelines and every other request.
   *
   * @return the camera
   */
  public MonocularCamera getCamera() {
    return camera;
  }

  /**
   * Gets the camera's name.
   *
   * @return the name
   */
  public String getName() {
    return config.camera.name;
  }
}
