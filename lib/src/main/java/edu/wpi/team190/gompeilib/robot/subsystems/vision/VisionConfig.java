package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;

import lombok.Builder;
import lombok.NonNull;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

/** How {@link Vision} accepts camera poses and weighs them. */
@Builder(setterPrefix = "with", toBuilder = true)
public class VisionConfig {
  /** The defaults. */
  public static final VisionConfig DEFAULT = VisionConfig.builder().build();

  /** Single-tag poses at or above this ambiguity, from 0 to 1, are dropped. */
  @Builder.Default public final double ambiguityThreshold = 0.4;

  /** Poses whose tags are farther than this on average are dropped. */
  @NonNull @Builder.Default public final Distance maxTagDistance = Meters.of(10.0);

  /** Poses farther than this outside the field are dropped. */
  @NonNull @Builder.Default public final Distance fieldBorderMargin = Meters.of(0.5);

  /** Heading-constrained poses are dropped while the robot turns faster than this. */
  @NonNull @Builder.Default
  public final AngularVelocity maxHeadingConstrainedYawRate = DegreesPerSecond.of(720.0);

  /**
   * A multi-tag pose sets the heading only while the robot drives slower than this on each axis.
   */
  @NonNull @Builder.Default
  public final LinearVelocity thetaGateMaxVelocity = MetersPerSecond.of(0.15);

  /** A multi-tag pose sets the heading only while the robot turns slower than this. */
  @NonNull @Builder.Default
  public final AngularVelocity thetaGateMaxAngularVelocity = RadiansPerSecond.of(0.05);

  /** Standard deviations grow with average tag distance raised to this power. */
  @Builder.Default public final double stdDevDistanceExponent = 1.2;

  /** Standard deviations shrink with tag count raised to this power. */
  @Builder.Default public final double stdDevTagCountExponent = 2.0;
}
