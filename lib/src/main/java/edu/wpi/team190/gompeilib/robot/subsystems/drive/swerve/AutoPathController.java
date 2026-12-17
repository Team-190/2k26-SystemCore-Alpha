package edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.controllers.PathFollowingController;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import edu.wpi.team190.gompeilib.GompeiLib;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * PathPlanner's holonomic path controller, with gains that can change. PathPlanner keeps the
 * controller it's configured with, and that controller's gains are fixed, so this passes calls to
 * one that's replaced whenever the gains change.
 */
final class AutoPathController implements PathFollowingController {
  private PPHolonomicDriveController controller;

  AutoPathController(PIDConstants translation, PIDConstants rotation) {
    setGains(translation, rotation);
  }

  void setGains(PIDConstants translation, PIDConstants rotation) {
    controller = new PPHolonomicDriveController(translation, rotation, GompeiLib.getLoopPeriod());
  }

  @Override
  public ChassisVelocities calculateRobotRelativeSpeeds(
      Pose2d currentPose, PathPlannerTrajectoryState targetState) {
    return controller.calculateRobotRelativeSpeeds(currentPose, targetState);
  }

  @Override
  public void reset(Pose2d currentPose, ChassisVelocities currentSpeeds) {
    controller.reset(currentPose, currentSpeeds);
  }

  @Override
  public boolean isHolonomic() {
    return controller.isHolonomic();
  }
}
