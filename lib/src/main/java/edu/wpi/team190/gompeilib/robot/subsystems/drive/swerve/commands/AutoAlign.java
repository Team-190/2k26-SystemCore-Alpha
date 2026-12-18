package edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;

import com.pathplanner.lib.config.PIDConstants;
import edu.wpi.team190.gompeilib.GompeiLib;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.constraints.LinearConstraints;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDrive;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDriveConstants.AutoAlignConstants;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import lombok.AccessLevel;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.LinearVelocityUnit;

/**
 * Drives the robot to a field pose: a profiled PID on each of x, y and heading, each following its
 * profile's velocity plus a correction toward where the profile says the robot should be. It
 * finishes once all three are within their goal tolerances, and stops the drive when it ends.
 *
 * <p>The target pose is read when the command starts. While aligning isn't possible (for example
 * with no tags in view), it holds still and plans again from wherever the robot is once it is. The
 * PID gains follow live edits to the constants' gains.
 */
public final class AutoAlign extends Command {
  private final SwerveDrive drive;
  private final Supplier<Pose2d> targetPoseSupplier;
  private final BooleanSupplier valid;
  private final Supplier<Pose2d> robotPose;

  @Getter(AccessLevel.PACKAGE)
  private Pose2d targetPose;

  @Getter(AccessLevel.PACKAGE)
  private final ProfiledPIDController xController;

  @Getter(AccessLevel.PACKAGE)
  private final ProfiledPIDController yController;

  @Getter(AccessLevel.PACKAGE)
  private final ProfiledPIDController headingController;

  /**
   * Creates the command.
   *
   * @throws IllegalArgumentException if any axis's max velocity or acceleration isn't positive and
   *     finite
   */
  AutoAlign(
      SwerveDrive drive,
      AutoAlignConstants constants,
      Supplier<Pose2d> robotPose,
      Supplier<Pose2d> targetPose,
      BooleanSupplier valid) {
    addRequirements(drive);

    this.drive = drive;
    this.targetPoseSupplier = targetPose;
    this.valid = valid;
    this.robotPose = robotPose;

    xController = translationController(constants.xGains(), constants.xConstraints());
    yController = translationController(constants.yGains(), constants.yConstraints());

    PIDConstants rotation = SwerveDrive.rotationConstants(constants.rotationGains());
    headingController =
        new ProfiledPIDController(
            rotation.kP,
            0.0,
            rotation.kD,
            new TrapezoidProfile.Constraints(
                constants.rotationConstraints().maxVelocity().get().in(RadiansPerSecond),
                // Must be finite: alpha-7 TrapezoidProfile computes inf * 0 = NaN otherwise
                constants
                    .rotationConstraints()
                    .maxAcceleration()
                    .get()
                    .in(RadiansPerSecondPerSecond)),
            GompeiLib.getLoopPeriod());
    headingController.enableContinuousInput(-Math.PI, Math.PI);
    // No velocity tolerance: WPILib never counts a tolerance of 0 as met
    headingController.setTolerance(
        constants.rotationConstraints().goalTolerance().get().in(Radians));
    constants
        .rotationGains()
        .onChange(
            gains -> {
              PIDConstants updated = SwerveDrive.rotationConstants(gains);
              headingController.setPID(updated.kP, 0.0, updated.kD);
            });
  }

  private static ProfiledPIDController translationController(
      Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit> gains,
      LinearConstraints constraints) {
    PIDConstants pid = SwerveDrive.translationConstants(gains);
    ProfiledPIDController controller =
        new ProfiledPIDController(
            pid.kP,
            0.0,
            pid.kD,
            new TrapezoidProfile.Constraints(
                constraints.maxVelocity().get().in(MetersPerSecond),
                // Must be finite: alpha-7 TrapezoidProfile computes inf * 0 = NaN otherwise
                constraints.maxAcceleration().get().in(MetersPerSecondPerSecond)),
            GompeiLib.getLoopPeriod());
    // No velocity tolerance: WPILib never counts a tolerance of 0 as met
    controller.setTolerance(constraints.goalTolerance().get().in(Meters));
    gains.onChange(
        updated -> {
          PIDConstants updatedPid = SwerveDrive.translationConstants(updated);
          controller.setPID(updatedPid.kP, 0.0, updatedPid.kD);
        });
    return controller;
  }

  @Override
  public void initialize() {
    targetPose = targetPoseSupplier.get();
    Logger.recordOutput("Drive/Auto Align/Goal", targetPose);
    resetControllers();
  }

  @Override
  public void execute() {
    ChassisVelocities speeds;
    if (valid.getAsBoolean()) {
      Pose2d pose = robotPose.get();
      speeds =
          new ChassisVelocities(
                  calculate(xController, targetPose.getX(), pose.getX()),
                  calculate(yController, targetPose.getY(), pose.getY()),
                  calculate(
                      headingController,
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
    return xController.atGoal() && yController.atGoal() && headingController.atGoal();
  }

  /** Starts each motion profile from the robot's current pose and field-relative velocity. */
  private void resetControllers() {
    Pose2d pose = robotPose.get();
    ChassisVelocities velocity =
        drive.getMeasuredChassisVelocities().toFieldRelative(pose.getRotation());
    xController.reset(pose.getX(), velocity.vx);
    yController.reset(pose.getY(), velocity.vy);
    headingController.reset(pose.getRotation().getRadians(), velocity.omega);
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
