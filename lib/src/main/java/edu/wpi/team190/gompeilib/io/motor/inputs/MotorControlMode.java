package edu.wpi.team190.gompeilib.io.motor.inputs;

/**
 * The control mode the motor controller reports it is running. Whether field-oriented control is
 * active is reported separately.
 */
public enum MotorControlMode {
  UNKNOWN,
  DISABLED,
  NEUTRAL,
  STATIC_BRAKE,
  COAST,
  FOLLOWER,
  TONE,
  UNAUTHORIZED,
  DUTY_CYCLE_OUTPUT,
  POSITION_DUTY_CYCLE,
  VELOCITY_DUTY_CYCLE,
  PROFILED_POSITION_DUTY_CYCLE,
  PROFILED_VELOCITY_DUTY_CYCLE,
  EXPONENTIAL_PROFILED_POSITION_DUTY_CYCLE,
  VOLTAGE_OUTPUT,
  POSITION_VOLTAGE,
  VELOCITY_VOLTAGE,
  PROFILED_POSITION_VOLTAGE,
  PROFILED_VELOCITY_VOLTAGE,
  EXPONENTIAL_PROFILED_POSITION_VOLTAGE,
  CURRENT_OUTPUT,
  POSITION_CURRENT,
  VELOCITY_CURRENT,
  PROFILED_POSITION_CURRENT,
  PROFILED_VELOCITY_CURRENT,
  EXPONENTIAL_PROFILED_POSITION_CURRENT;

  /**
   * Returns whether this mode closes the loop on position.
   *
   * @return true for position modes, profiled or not
   */
  public boolean isPosition() {
    return name().contains("POSITION");
  }

  /**
   * Returns whether this mode closes the loop on velocity.
   *
   * @return true for velocity modes, profiled or not
   */
  public boolean isVelocity() {
    return name().contains("VELOCITY");
  }
}
