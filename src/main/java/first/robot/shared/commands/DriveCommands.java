package first.robot.shared.commands;

import static org.wpilib.units.Units.MetersPerSecondPerSecond;

import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDrive;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDriveConstants;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDriveConstants.AutoAlignConstants;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands.SwerveDriveCommands;
import first.robot.FieldConstants;
import first.robot.util.AllianceFlipUtil;
import java.util.function.Supplier;
import lombok.Getter;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;

/**
 * Drive commands the robots share, built on GompeiLib's {@link SwerveDriveCommands}. Joystick
 * driving is bound in each robot container with {@link SwerveDriveCommands#joystickDrive}.
 */
public final class DriveCommands {
  private DriveCommands() {}

  /** The field direction the driver's cardinal lock holds, picked by {@link #pickCardinal}. */
  @Getter private static Rotation2d cardinalDirection = Rotation2d.ZERO;

  @Getter private static double slowFactor = 0.5;

  /**
   * Picks the cardinal direction nearest a heading for the cardinal lock to hold.
   *
   * @param heading the robot's field heading
   */
  public static void pickCardinal(Rotation2d heading) {
    cardinalDirection =
        Rotation2d.fromRadians(
            Math.round(heading.getRadians() / (Math.PI / 2.0)) * (Math.PI / 2.0));
  }

  public static Command incrementSlowFactor() {
    return Commands.runOnce(() -> slowFactor = Math.min(slowFactor + 0.05, 1.0));
  }

  public static Command decrementSlowFactor() {
    return Commands.runOnce(() -> slowFactor = Math.max(slowFactor - 0.05, 0.0));
  }

  public static boolean atAngle(Rotation2d currentRotation, Rotation2d targetRotation) {
    return Math.abs(currentRotation.minus(targetRotation).getRadians())
        <= Units.degreesToRadians(2.0);
  }

  /**
   * Turns in place to a field heading.
   *
   * @param drive the drive
   * @param driveConstants the drive's constants, whose rotation gains turn it
   * @param heading the robot's field heading
   * @param target the field heading to face, such as toward the hub
   */
  public static Command aimAt(
      SwerveDrive drive,
      SwerveDriveConstants driveConstants,
      Supplier<Rotation2d> heading,
      Supplier<Rotation2d> target) {
    return SwerveDriveCommands.rotateToAngle(drive, driveConstants, heading, target);
  }

  public static Command autoAlignPoseCommand(
      SwerveDrive drive,
      Supplier<Pose2d> robotPoseSupplier,
      Supplier<Pose2d> targetPose,
      AutoAlignConstants constants) {
    return new AutoAlignCommand(
        drive,
        targetPose,
        () -> true,
        robotPoseSupplier,
        constants,
        // Must be finite: the alpha TrapezoidProfile computes inf * 0 = NaN otherwise
        constants.xConstraints().maxAcceleration().get().in(MetersPerSecondPerSecond));
  }

  public static Command autoAlignTowerCommand(
      SwerveDrive drive, Supplier<Pose2d> robotPoseSupplier, AutoAlignConstants constants) {
    return autoAlignPoseCommand(
        drive,
        robotPoseSupplier,
        // Read when the command starts, once the alliance is known
        () -> AllianceFlipUtil.apply(new Pose2d(FieldConstants.Tower.centerPoint, Rotation2d.ZERO)),
        constants);
  }
}
