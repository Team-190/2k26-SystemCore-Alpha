package edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces;

import edu.wpi.team190.gompeilib.io.base.ConnectedIO;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.inputs.CoprocessorTelemetry;

/**
 * One computer that processes camera frames. A Limelight is a coprocessor and a camera in one; a
 * coprocessor serving several USB cameras is one coprocessor and several cameras.
 */
public interface CoprocessorIO extends ConnectedIO {
  /** Builds coprocessors that read nothing, for log replay. */
  CoprocessorIOFactory REPLAY_FACTORY = config -> new CoprocessorIO() {};

  /**
   * Fills {@code telemetry} with the coprocessor's latest readings.
   *
   * @param telemetry the telemetry to fill
   */
  default void updateInputs(CoprocessorTelemetry telemetry) {}
}
