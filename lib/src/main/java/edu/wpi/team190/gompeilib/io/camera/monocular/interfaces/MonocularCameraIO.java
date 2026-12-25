package edu.wpi.team190.gompeilib.io.camera.monocular.interfaces;

import edu.wpi.team190.gompeilib.io.base.ConnectedIO;
import edu.wpi.team190.gompeilib.io.base.PoseResettableIO;
import edu.wpi.team190.gompeilib.io.base.RequestControllableIO;
import edu.wpi.team190.gompeilib.io.base.RobotOrientationConsumerIO;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraTelemetry;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.MonocularCameraRequest;

/**
 * One monocular camera sensor. The computer that processes its frames is a separate {@link
 * edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces.CoprocessorIO}. Implementations run
 * every {@link MonocularCameraRequest} the device supports and throw {@link
 * UnsupportedOperationException} for the rest; subsystems decide which requests to send.
 */
public interface MonocularCameraIO
    extends ConnectedIO,
        RequestControllableIO<MonocularCameraRequest>,
        PoseResettableIO,
        RobotOrientationConsumerIO {
  /**
   * Fills {@code telemetry} with the camera's latest readings, and what it observed in every frame
   * received since the last call.
   *
   * @param telemetry the telemetry to fill
   */
  default void updateInputs(MonocularCameraTelemetry telemetry) {}

  /**
   * Reports what the camera can do beyond reporting frames.
   *
   * @return the camera's capabilities
   */
  default MonocularCameraCapabilities capabilities() {
    return MonocularCameraCapabilities.NONE;
  }

  /**
   * Returns a camera for log replay: telemetry, observations included, comes from the log, so it
   * reads nothing and applies no requests.
   *
   * @param capabilities the capabilities of the camera that made the log, so the camera component
   *     sends the same requests it did
   * @return the replay camera
   */
  static MonocularCameraIO replay(MonocularCameraCapabilities capabilities) {
    return new MonocularCameraIO() {
      @Override
      public void setControl(MonocularCameraRequest request) {}

      @Override
      public MonocularCameraCapabilities capabilities() {
        return capabilities;
      }
    };
  }

  /**
   * Builds {@link #replay} cameras.
   *
   * @param capabilities the capabilities of the camera that made the log, so the camera component
   *     sends the same requests it did
   * @return the factory
   */
  static MonocularCameraIOFactory replayFactory(MonocularCameraCapabilities capabilities) {
    return config -> replay(capabilities);
  }
}
