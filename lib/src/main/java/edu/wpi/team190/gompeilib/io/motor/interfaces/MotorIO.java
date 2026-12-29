package edu.wpi.team190.gompeilib.io.motor.interfaces;

import edu.wpi.team190.gompeilib.io.base.ConnectedIO;
import edu.wpi.team190.gompeilib.io.base.CurrentLimitConfigurableIO;
import edu.wpi.team190.gompeilib.io.base.GainSlotControllableIO;
import edu.wpi.team190.gompeilib.io.base.MotionProfileConfigurableIO;
import edu.wpi.team190.gompeilib.io.base.PositionResettableIO;
import edu.wpi.team190.gompeilib.io.base.RequestControllableIO;
import edu.wpi.team190.gompeilib.io.base.StickyFaultClearableIO;
import edu.wpi.team190.gompeilib.io.base.TorqueCurrentLimitConfigurableIO;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorSignalGroup;
import edu.wpi.team190.gompeilib.io.motor.inputs.MotorTelemetry;
import edu.wpi.team190.gompeilib.io.motor.outputs.MotorRequest;

/**
 * One physical motor controller. Implementations run every {@link MotorRequest} the device supports
 * and throw {@link UnsupportedOperationException} for the rest; subsystems decide which requests to
 * send.
 */
public interface MotorIO
    extends ConnectedIO,
        RequestControllableIO<MotorRequest>,
        PositionResettableIO,
        GainSlotControllableIO,
        MotionProfileConfigurableIO,
        CurrentLimitConfigurableIO,
        TorqueCurrentLimitConfigurableIO,
        StickyFaultClearableIO {

  /**
   * Fills {@code telemetry} with the motor's latest readings.
   *
   * @param telemetry the telemetry to fill
   */
  default void updateInputs(MotorTelemetry telemetry) {}

  /**
   * Returns whether the last {@link #updateInputs} read new data for a signal group. A group with
   * nothing new keeps its previous values, so it needn't be logged again. Defaults to always, for
   * devices that refresh every reading each cycle.
   *
   * @param group the group
   * @return whether the group has new data
   */
  default boolean hasNewData(MotorSignalGroup group) {
    return true;
  }

  /**
   * Returns a motor for log replay: telemetry comes from the log, so it reads nothing and applies
   * no requests.
   *
   * @return the replay motor
   */
  static MotorIO replay() {
    return request -> {};
  }

  /** Builds {@link #replay()} motors. */
  MotorIOFactory REPLAY_FACTORY =
      new MotorIOFactory() {
        @Override
        public MotorIO create(MotorConfig config) {
          return replay();
        }

        @Override
        public String family() {
          return "Replay";
        }

        // Replayed followers do nothing, but must count as hardware followers so a group accepts
        // the
        // same closed-loop requests in replay as it does on the robot.
        @Override
        public boolean supportsHardwareFollowing() {
          return true;
        }
      };
}
