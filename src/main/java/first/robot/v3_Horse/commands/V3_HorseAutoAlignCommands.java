package first.robot.v3_Horse.commands;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;

import edu.wpi.team190.gompeilib.GompeiLib;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDrive;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDriveConstants.AutoAlignConstants;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;

public class V3_HorseAutoAlignCommands extends Command {
  private final SwerveDrive drive;
  private final Supplier<Pose2d> targetPoseSupplier;
  private final BooleanSupplier valid;
  private final Supplier<Pose2d> robotPose;

  private Pose2d targetPose;
  private ChassisVelocities speeds;

  private final ProfiledPIDController alignXController;
  private final ProfiledPIDController alignYController;
  private final ProfiledPIDController alignHeadingController;

  /**
   * Creates a new AutoAlignCommand.
   *
   * @param drive The swerve drive subsystem on which this command will run
   * @param targetPose The pose to which the robot will attempt to align, read when the command
   *     starts
   * @param valid A boolean supplier that returns true when auto aligning is possible (e.g. when
   *     tags are visible)
   * @param robotPose A supplier that returns the robot's current pose
   * @param constants The swerve drive constants
   */
  public V3_HorseAutoAlignCommands(
      SwerveDrive drive,
      Supplier<Pose2d> targetPose,
      BooleanSupplier valid,
      Supplier<Pose2d> robotPose,
      AutoAlignConstants constants,
      double maxAccelerationMetersPerSecond) {
    this.addRequirements(drive);

    this.drive = drive;
    this.targetPoseSupplier = targetPose;
    this.valid = valid;
    this.robotPose = robotPose;

    alignXController =
        new ProfiledPIDController(
            SwerveDrive.translationConstants(constants.xGains()).kP,
            0.0,
            SwerveDrive.translationConstants(constants.xGains()).kD,
            new TrapezoidProfile.Constraints(
                constants.xConstraints().maxVelocity().get().in(MetersPerSecond),
                maxAccelerationMetersPerSecond),
            GompeiLib.getLoopPeriod());
    alignYController =
        new ProfiledPIDController(
            SwerveDrive.translationConstants(constants.yGains()).kP,
            0.0,
            SwerveDrive.translationConstants(constants.yGains()).kD,
            new TrapezoidProfile.Constraints(
                constants.yConstraints().maxVelocity().get().in(MetersPerSecond),
                maxAccelerationMetersPerSecond),
            GompeiLib.getLoopPeriod());
    alignHeadingController =
        new ProfiledPIDController(
            SwerveDrive.rotationConstants(constants.rotationGains()).kP,
            0.0,
            SwerveDrive.rotationConstants(constants.rotationGains()).kD,
            new TrapezoidProfile.Constraints(
                constants.rotationConstraints().maxVelocity().get().in(RadiansPerSecond),
                // Must be finite: alpha-7 TrapezoidProfile computes inf * 0 = NaN otherwise
                constants
                    .rotationConstraints()
                    .maxAcceleration()
                    .get()
                    .in(RadiansPerSecondPerSecond)),
            GompeiLib.getLoopPeriod());

    // No velocity tolerance: WPILib never counts a tolerance of 0 as met
    alignXController.setTolerance(constants.xConstraints().goalTolerance().get().in(Meters));
    alignYController.setTolerance(constants.yConstraints().goalTolerance().get().in(Meters));

    alignHeadingController.enableContinuousInput(-Math.PI, Math.PI);
    alignHeadingController.setTolerance(
        constants.rotationConstraints().goalTolerance().get().in(Radians));
    speeds = new ChassisVelocities();
  }

  @Override
  public void initialize() {
    targetPose = targetPoseSupplier.get();
    Logger.recordOutput("Drive/Auto Align/Goal", targetPose);
    resetControllers();
  }

  @Override
  public void execute() {
    if (valid.getAsBoolean()) {
      Pose2d pose = robotPose.get();
      speeds =
          new ChassisVelocities(
                  calculate(alignXController, targetPose.getX(), pose.getX()),
                  calculate(alignYController, targetPose.getY(), pose.getY()),
                  calculate(
                      alignHeadingController,
                      targetPose.getRotation().getRadians(),
                      pose.getRotation().getRadians()))
              .toRobotRelative(pose.getRotation());
    } else {
      // Plan again from wherever the robot is once aligning is possible
      resetControllers();
      speeds = new ChassisVelocities();
    }
    Logger.recordOutput("Drive/Auto Align/speeds", speeds);
    drive.runVelocity(speeds);
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
  }

  @Override
  public boolean isFinished() {
    // Return true when the command should end
    return alignXController.atGoal()
        && alignYController.atGoal()
        && alignHeadingController.atGoal();
  }

  /** Starts each motion profile from the robot's current pose and field-relative velocity. */
  private void resetControllers() {
    Pose2d pose = robotPose.get();
    ChassisVelocities velocity =
        drive.getMeasuredChassisVelocities().toFieldRelative(pose.getRotation());
    alignXController.reset(pose.getX(), velocity.vx);
    alignYController.reset(pose.getY(), velocity.vy);
    alignHeadingController.reset(pose.getRotation().getRadians(), velocity.omega);
  }

  /**
   * Returns the velocity that follows the profile: the profile's planned velocity, plus a
   * correction for how far the robot is from where the profile says it should be.
   */
  private static double calculate(
      ProfiledPIDController controller, double goal, double measurement) {
    double correction = controller.calculate(measurement, goal);
    return controller.getSetpoint().velocity + correction;
  }
}
