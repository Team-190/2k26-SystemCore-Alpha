package edu.wpi.team190.gompeilib.io.base;

import org.wpilib.math.geometry.Pose3d;

/** Capability interface for hardware whos robot relative pose can be reset */
public interface PoseResettableIO {
  /**
   * Sets the current pose to the given value.
   *
   * @param pose the new pose
   */
  default void setPose(Pose3d pose) {}
}
