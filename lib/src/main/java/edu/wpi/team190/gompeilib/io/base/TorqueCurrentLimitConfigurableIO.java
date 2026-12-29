package edu.wpi.team190.gompeilib.io.base;

import edu.wpi.team190.gompeilib.io.motor.config.TorqueCurrentLimits;

/** Capability interface for hardware whose peak torque current can change while running. */
public interface TorqueCurrentLimitConfigurableIO {
  /**
   * Updates the peak torque current in each direction.
   *
   * @param torqueCurrentLimits the new limits
   */
  default void updateTorqueCurrentLimits(TorqueCurrentLimits torqueCurrentLimits) {}
}
