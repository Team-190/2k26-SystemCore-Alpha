package edu.wpi.team190.gompeilib.io.base;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

/**
 * Capability interface for hardware that localizes with the robot's orientation, such as a camera
 * that solves for pose with a known heading. Unlike {@link YawResettableIO}, which resets the
 * device's own yaw once, this is fed the robot's orientation every cycle.
 */
public interface RobotOrientationConsumerIO {
  /**
   * Sets the robot's current orientation.
   *
   * @param yaw the robot's field-relative yaw
   * @param yawRate the robot's yaw rate
   */
  default void setRobotOrientation(Angle yaw, AngularVelocity yawRate) {}
}
