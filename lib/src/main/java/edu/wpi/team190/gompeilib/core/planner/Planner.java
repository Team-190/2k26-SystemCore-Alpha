package edu.wpi.team190.gompeilib.core.planner;

import edu.wpi.team190.gompeilib.core.planner.paths.Path;
import java.util.ArrayList;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.RunCommand;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;

public class Planner {

  private final Consumer<ChassisVelocities> driveCommand;
  private final Subsystem drive;
  private final Supplier<Pose2d> robotPose;
  private ArrayList<Path> paths = new ArrayList<>();

  public Planner(
      Subsystem drive, Consumer<ChassisVelocities> driveCommand, Supplier<Pose2d> robotPose) {
    this.driveCommand = driveCommand;
    this.robotPose = robotPose;
    this.drive = drive;
  }

  // order matters :thumbsup:
  public Planner addPath(Path path) {
    paths.add(path);
    return this;
  }

  public Command build() {
    Timer timer = new Timer();
    Command command =
        new InstantCommand(
                () -> {
                  timer.restart();
                })
            .andThen(
                new RunCommand(
                    () -> {
                      Path path = paths.getFirst();
                      Pose2d targetPose = path.sample(timer.get() / path.getTime());
                      Pose2d currentpose = robotPose.get();
                      Rotation2d theta =
                          targetPose.minus(currentpose).getTranslation().getAngle().get();
                      double targetVel = timer.get() * path.getPathConstraints().getMaxAccel();
                      targetVel =
                          targetVel > path.getPathConstraints().getMaxVel()
                              ? path.getPathConstraints().getMaxVel()
                              : targetVel;
                      double omega =
                          (targetPose.getRotation().getRadians()
                              - currentpose.getRotation().getRadians());
                      Translation2d vec = new Translation2d(targetVel, theta);
                      ChassisVelocities vel = new ChassisVelocities(vec.getX(), vec.getY(), omega);
                      Logger.recordOutput("PlannerTargetVel", omega);
                      driveCommand.accept(vel);
                    }))
            .until(
                () -> {
                  return robotPose
                          .get()
                          .getTranslation()
                          .getDistance(paths.getFirst().getEndPose().getTranslation())
                      < 0.2;
                });
    command.addRequirements(drive);
    return command;
  }
}
