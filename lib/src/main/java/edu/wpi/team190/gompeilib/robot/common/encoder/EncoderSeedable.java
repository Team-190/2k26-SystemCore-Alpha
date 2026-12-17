package edu.wpi.team190.gompeilib.robot.common.encoder;

import edu.wpi.team190.gompeilib.robot.common.core.Mechanism;

/** A mechanism that can seed its motors' position from an absolute encoder. */
public interface EncoderSeedable extends Mechanism {
  /**
   * Returns the mechanism's encoder seed.
   *
   * @return the encoder seed
   */
  EncoderSeed encoderSeed();

  /**
   * Resets the motors' position to the absolute encoder's latest reading. If the encoder
   * isn't connected, reports an error and leaves the position alone.
   *
   * @return whether the position was seeded
   */
  default boolean seedPositionFromEncoder() {
    return encoderSeed().seedPosition();
  }
}
