package edu.wpi.team190.gompeilib.math;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;

import edu.wpi.team190.gompeilib.GompeiLib;
import java.util.function.Function;
import lombok.Builder;
import lombok.NonNull;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;

/**
 * Solves a shot from a moving robot. It shoots from where the robot will be when the game piece
 * lands: it advances the robot along its velocity by the time of flight to the target, looks up the
 * time of flight from that new distance, and repeats until the distance settles. The hood angle and
 * flywheel speed come from that distance.
 *
 * <p>The robot's interpolation tables stay with the robot: it passes them in as functions of
 * distance. One solver keeps filter state between calls, so use one per shooter and call it every
 * loop.
 */
public class MovingShotSolver {
  /**
   * How the solver iterates and smooths.
   *
   * @param convergenceThreshold the change in distance between iterations that counts as settled
   * @param maxIterations the most iterations to run
   * @param minDistance the shortest distance a shot is valid at; tables are read no closer
   * @param movingLinearThreshold the speed above which the robot counts as moving
   * @param movingAngularThreshold the turn rate above which the robot counts as moving
   * @param hoodTimeConstant the time constant of the low-pass filter on the hood angle
   * @param hoodVelocityTaps how many loops the hood velocity is averaged over
   */
  @Builder(setterPrefix = "with")
  public record Config(
      @NonNull Distance convergenceThreshold,
      int maxIterations,
      @NonNull Distance minDistance,
      @NonNull LinearVelocity movingLinearThreshold,
      @NonNull AngularVelocity movingAngularThreshold,
      @NonNull Time hoodTimeConstant,
      int hoodVelocityTaps) {

    /** 5 mm convergence over at most 20 iterations, 0.5 m minimum, 60 ms hood smoothing. */
    public static final Config DEFAULT =
        new Config(
            Meters.of(0.005),
            20,
            Meters.of(0.5),
            MetersPerSecond.of(0.02),
            RadiansPerSecond.of(0.05),
            Seconds.of(0.06),
            5);

    public Config {
      if (maxIterations < 1) throw new IllegalArgumentException("Needs at least one iteration");
      if (hoodVelocityTaps < 1) throw new IllegalArgumentException("Needs at least one tap");
    }
  }

  /**
   * A solved shot.
   *
   * @param isValid whether the robot will be far enough from the target to shoot
   * @param lookaheadPose where the robot will be when the game piece lands
   * @param shooterPosition where the shooter will be then
   * @param distance the shooter's distance to the target then
   * @param hoodAngle the filtered hood angle for that distance
   * @param aimVelocity the field angular velocity that keeps the shooter aimed at the target as the
   *     robot moves, zero when it isn't moving
   * @param hoodVelocity the filtered hood angle's rate of change
   * @param flywheelSpeed the flywheel speed for that distance
   */
  public record Solution(
      boolean isValid,
      Pose2d lookaheadPose,
      Translation2d shooterPosition,
      Distance distance,
      Rotation2d hoodAngle,
      AngularVelocity aimVelocity,
      AngularVelocity hoodVelocity,
      AngularVelocity flywheelSpeed) {}

  private final Config config;
  private final LinearFilter hoodSetpointFilter;
  private final LinearFilter hoodVelocityFilter;
  private Rotation2d lastHoodAngle;

  /** Creates a solver with the {@link Config#DEFAULT default config}. */
  public MovingShotSolver() {
    this(Config.DEFAULT);
  }

  /**
   * Creates a solver.
   *
   * @param config how it iterates and smooths
   */
  public MovingShotSolver(Config config) {
    this.config = config;
    hoodSetpointFilter =
        LinearFilter.singlePoleIIR(
            config.hoodTimeConstant().in(Seconds), GompeiLib.getLoopPeriod());
    hoodVelocityFilter = LinearFilter.movingAverage(config.hoodVelocityTaps());
  }

  /** Forgets the filters' history, such as when shooting starts again. */
  public void reset() {
    lastHoodAngle = null;
    hoodVelocityFilter.reset();
    hoodSetpointFilter.reset();
  }

  /**
   * Solves the shot for this loop.
   *
   * @param robotPose the robot's field pose
   * @param target the field translation to hit
   * @param robotToShooter where the shooter is on the robot
   * @param robotRelativeVelocity the robot's robot-relative velocity
   * @param phaseDelay how far ahead to advance the robot first, for latency between measuring its
   *     pose and the shot leaving
   * @param timeOfFlight the time of flight at a distance
   * @param hoodAngle the hood angle for a distance
   * @param flywheelSpeed the flywheel speed for a distance
   * @return the shot
   */
  public Solution solve(
      Pose2d robotPose,
      Translation2d target,
      Transform2d robotToShooter,
      ChassisVelocities robotRelativeVelocity,
      Time phaseDelay,
      Function<Distance, Time> timeOfFlight,
      Function<Distance, Rotation2d> hoodAngle,
      Function<Distance, AngularVelocity> flywheelSpeed) {
    double minDistance = config.minDistance().in(Meters);
    double convergence = config.convergenceThreshold().in(Meters);

    ChassisVelocities fieldVelocity =
        robotRelativeVelocity.toFieldRelative(robotPose.getRotation());

    boolean moving =
        Math.hypot(fieldVelocity.vx, fieldVelocity.vy)
                > config.movingLinearThreshold().in(MetersPerSecond)
            || Math.abs(fieldVelocity.omega) > config.movingAngularThreshold().in(RadiansPerSecond);

    Pose2d basePose =
        moving
            ? robotPose.plus(robotRelativeVelocity.toTwist2d(phaseDelay.in(Seconds)).exp())
            : robotPose;

    Translation2d shooterPosition = basePose.transformBy(robotToShooter).getTranslation();
    double lookaheadDistance = target.getDistance(shooterPosition);
    Pose2d lookaheadPose = basePose;

    for (int i = 0; i < config.maxIterations(); i++) {
      double clampedDistance = Math.max(lookaheadDistance, minDistance);
      double t = timeOfFlight.apply(Meters.of(clampedDistance)).in(Seconds);

      Pose2d futurePose =
          new Pose2d(
              basePose
                  .getTranslation()
                  .plus(new Translation2d(fieldVelocity.vx * t, fieldVelocity.vy * t)),
              basePose.getRotation());
      Translation2d nextShooterPosition = futurePose.transformBy(robotToShooter).getTranslation();
      double newDistance = target.getDistance(nextShooterPosition);

      boolean settled = Math.abs(newDistance - lookaheadDistance) < convergence;
      lookaheadPose = futurePose;
      shooterPosition = nextShooterPosition;
      lookaheadDistance = newDistance;
      if (settled) break;
    }

    boolean isValid = lookaheadDistance >= minDistance;
    Distance clampedDistance = Meters.of(Math.max(lookaheadDistance, minDistance));

    Rotation2d rawHoodAngle = hoodAngle.apply(clampedDistance);
    Rotation2d currentHoodAngle =
        Rotation2d.fromRadians(hoodSetpointFilter.calculate(rawHoodAngle.getRadians()));
    if (lastHoodAngle == null) lastHoodAngle = currentHoodAngle;

    // The line of sight to the target turns at d(atan2(y, x))/dt, where the target's offset moves
    // at minus the robot's velocity
    Translation2d toTarget = target.minus(shooterPosition);
    double distanceSquared = Math.max(toTarget.getNorm() * toTarget.getNorm(), 1e-4);
    AngularVelocity aimVelocity =
        moving
            ? RadiansPerSecond.of(
                (toTarget.getY() * fieldVelocity.vx - toTarget.getX() * fieldVelocity.vy)
                    / distanceSquared)
            : RadiansPerSecond.zero();

    AngularVelocity hoodVelocity =
        RadiansPerSecond.of(
            hoodVelocityFilter.calculate(
                currentHoodAngle.minus(lastHoodAngle).getRadians() / GompeiLib.getLoopPeriod()));
    lastHoodAngle = currentHoodAngle;

    return new Solution(
        isValid,
        lookaheadPose,
        shooterPosition,
        Meters.of(lookaheadDistance),
        currentHoodAngle,
        aimVelocity,
        hoodVelocity,
        flywheelSpeed.apply(clampedDistance));
  }
}
