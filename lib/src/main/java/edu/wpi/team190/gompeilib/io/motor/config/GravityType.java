package edu.wpi.team190.gompeilib.io.motor.config;

/** How gravity loads a mechanism, and so how its {@code kG} is applied. */
public enum GravityType {
  /** Gravity doesn't load the mechanism, as for a horizontal extension; {@code kG} is ignored. */
  NONE,
  /** {@code kG} is a constant, as for an elevator. */
  CONSTANT,
  /** {@code kG} is scaled by the cosine of the position, as for an arm. */
  COSINE;
}
