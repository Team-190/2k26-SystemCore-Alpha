package first.robot.shared.subsystems.fourbarlinkage;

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

  @NonNull public final Rotation2d intakeAngleOffset;
  @NonNull public final Rotation2d zeroOffset;

  @NonNull public final LinkLengths linkLengths;
  @NonNull public final LinkBounds linkBounds;

  @NonNull public final LinkConstants linkConstants;

  @NonNull public final Double pinLength;
  @NonNull public final Translation3d linkageOffset;

  public record LinkLengths(double AB, double BC, double CD, double DA) {}

  public record LinkBounds(double MIN, double PHASE_1, double PHASE_2, double MAX) {}

  public record LinkConstants(double RADIUS_1, double RADIUS_2, double CENTER_OFFSET) {}

  public record LinkageState(Pose3d pose, Rotation2d rotation) {}
}
