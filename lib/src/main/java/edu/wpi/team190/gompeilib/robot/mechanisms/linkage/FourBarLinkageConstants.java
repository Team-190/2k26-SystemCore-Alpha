package edu.wpi.team190.gompeilib.robot.mechanisms.linkage;

import edu.wpi.team190.gompeilib.io.encoder.config.AbsoluteEncoderConfig;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import lombok.Builder;
import lombok.NonNull;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Angle;

/** A four-bar linkage driven at its crank, which is an arm. */
@Builder(setterPrefix = "with")
public class FourBarLinkageConstants {

  /**
   * The crank's motor, travel, plant, constraints and characterization. Its slot gains should use
   * cosine gravity.
   */
  @NonNull public final ArmConstants arm;

  /** An absolute encoder on the crank that's logged, or null if there isn't one. */
  public final AbsoluteEncoderConfig encoder;

  /** The crank's angle at boot. The linkage must be there when the robot turns on. */
  @NonNull public final Angle startAngle;

  /** The ground link's angle from horizontal. */
  @NonNull public final Rotation2d intakeAngleOffset;

  /** The crank angle the kinematics count from. */
  @NonNull public final Rotation2d zeroOffset;

  /** The links' lengths, in meters. */
  @NonNull public final LinkLengths linkLengths;

  /** The crank angles between the linkage's motion phases, for mechanism-specific use. */
  @NonNull public final LinkBounds linkBounds;

  /** Radii and offsets of the linkage's parts, for mechanism-specific use. */
  @NonNull public final LinkConstants linkConstants;

  /** The length of the pin the follower drives, in meters, for mechanism-specific use. */
  @NonNull public final Double pinLength;

  /** Where the crank's pivot is on the robot, in meters. */
  @NonNull public final Translation3d linkageOffset;

  /**
   * The links' lengths, in meters.
   *
   * @param AB the crank's length
   * @param BC the coupler's length
   * @param CD the follower's length
   * @param DA the ground link's length
   */
  public record LinkLengths(double AB, double BC, double CD, double DA) {}

  /**
   * The crank angles between the linkage's motion phases.
   *
   * @param MIN the lowest angle
   * @param PHASE_1 the end of the first phase
   * @param PHASE_2 the end of the second phase
   * @param MAX the highest angle
   */
  public record LinkBounds(double MIN, double PHASE_1, double PHASE_2, double MAX) {}

  /**
   * Radii and offsets of the linkage's parts.
   *
   * @param RADIUS_1 the first radius
   * @param RADIUS_2 the second radius
   * @param CENTER_OFFSET the center offset
   */
  public record LinkConstants(double RADIUS_1, double RADIUS_2, double CENTER_OFFSET) {}

  /**
   * Where one link is.
   *
   * @param pose the link's pose relative to the crank's pivot
   * @param rotation the link's angle in the linkage's plane
   */
  public record LinkageState(Pose3d pose, Rotation2d rotation) {}
}
