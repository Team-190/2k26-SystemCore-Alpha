package edu.wpi.team190.gompeilib.core.planner.paths;

public class PathConstraints {

  private final double maxAcceleration;
  private final double maxVelocity;

  public PathConstraints(double maxAcceleration, double maxVelocity) {
    this.maxAcceleration = maxAcceleration;
    this.maxVelocity = maxVelocity;
  }

  public double getMaxAccel() {
    return maxAcceleration;
  }

  public double getMaxVel() {
    return maxVelocity;
  }
}
