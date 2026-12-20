package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

/**
 * Everything decoded from a camera's frames since the last cycle, oldest first.
 *
 * @param frames every frame
 * @param fiducials fiducials, across every frame
 * @param poses robot poses, across every frame
 * @param detections detected objects, across every frame
 * @param detectionClassNames class name of each detection, by index into {@code detections}
 */
public record MonocularCameraObservations(
    FrameObservation[] frames,
    FiducialObservation[] fiducials,
    PoseObservation[] poses,
    DetectionObservation[] detections,
    String[] detectionClassNames) {
  /** Nothing observed */
  public static final MonocularCameraObservations EMPTY =
      new MonocularCameraObservations(
          new FrameObservation[] {},
          new FiducialObservation[] {},
          new PoseObservation[] {},
          new DetectionObservation[] {},
          new String[] {});
}
