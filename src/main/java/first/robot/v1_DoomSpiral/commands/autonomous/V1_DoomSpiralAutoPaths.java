package first.robot.v1_DoomSpiral.commands.autonomous;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;
import first.robot.shared.commands.AdjustPathCommand;
import first.robot.shared.commands.AdjustPathCommand.PathAdjustmentMode;
import first.robot.util.AllianceFlipUtil;
import first.robot.util.Elastic;
import first.robot.v1_DoomSpiral.V1_DoomSpiralConstants;
import first.robot.v1_DoomSpiral.V1_DoomSpiralRobotState;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.button.Trigger;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;

/** Loads and follows the V1 PathPlanner paths, ported from its Choreo trajectories. */
public final class V1_DoomSpiralAutoPaths {
  /** Becomes true 16 seconds into autonomous, when the trench autos may head back to mid. */
  public static final Trigger GO_BACK_TRIGGER =
      RobotModeTriggers.autonomous().debounce(16, Debouncer.DebounceType.RISING);

  private V1_DoomSpiralAutoPaths() {}

  /**
   * Loads a path from {@code deploy/pathplanner/paths}, raising a dashboard error if it fails.
   *
   * @param name the path file's name, without its extension
   * @param mirror whether to mirror the path to the other side of the field
   * @return the path, or null if it couldn't be loaded
   */
  public static PathPlannerPath load(String name, boolean mirror) {
    try {
      PathPlannerPath path = PathPlannerPath.fromPathFile(name);
      return mirror ? path.mirrorPath() : path;
    } catch (Exception e) {
      e.printStackTrace();
      Elastic.sendNotification(
          new Elastic.Notification(
              Elastic.NotificationLevel.ERROR, "Failed to load " + name + " path", e.getMessage()));
      return null;
    }
  }

  /** The blue-side pose a path starts at. */
  public static Pose2d startPose(PathPlannerPath path) {
    return path.getStartingHolonomicPose().orElse(new Pose2d());
  }

  /** The blue-side pose a path ends at. */
  public static Pose2d endPose(PathPlannerPath path) {
    return new Pose2d(
        path.getPoint(path.numPoints() - 1).position, path.getGoalEndState().rotation());
  }

  /**
   * Resets the robot's pose to a blue-side pose, flipped for the robot's alliance.
   *
   * @param bluePose the pose on the blue side
   * @return the command
   */
  public static Command resetPose(Pose2d bluePose) {
    return Commands.runOnce(
        () -> V1_DoomSpiralRobotState.resetPose(AllianceFlipUtil.apply(bluePose)));
  }

  /**
   * Pathfinds to a path's end if the robot is short of it, as when following it fell behind.
   *
   * @param path the path
   * @param adjustmentModeSupplier how to correct toward the path's end
   * @return the command
   */
  public static Command correctToEnd(
      PathPlannerPath path, Supplier<PathAdjustmentMode[]> adjustmentModeSupplier) {
    Pose2d end = endPose(path);
    Supplier<Pose2d> target = () -> AllianceFlipUtil.apply(end);
    return new AdjustPathCommand(target, 0, adjustmentModeSupplier)
        .onlyWhile(
            () ->
                V1_DoomSpiralRobotState.getGlobalPose()
                        .getTranslation()
                        .getDistance(target.get().getTranslation())
                    >= V1_DoomSpiralConstants.AUTO_CORRECTION_THRESHOLD_METERS);
  }

  /**
   * Pathfinds to a path's end if the robot is short of it, with every adjustment mode available.
   *
   * @param path the path
   * @return the command
   */
  public static Command correctToEnd(PathPlannerPath path) {
    return correctToEnd(
        path, () -> new PathAdjustmentMode[] {PathAdjustmentMode.USE_ANY_AVAILABLE});
  }

  /**
   * Follows a path, then pathfinds the rest of the way to its end if the robot finished short of
   * it.
   *
   * @param path the path
   * @param adjustmentModeSupplier how to correct toward the path's end
   * @return the command
   */
  public static Command followAndCorrect(
      PathPlannerPath path, Supplier<PathAdjustmentMode[]> adjustmentModeSupplier) {
    return Commands.sequence(
        AutoBuilder.followPath(path), correctToEnd(path, adjustmentModeSupplier));
  }

  /**
   * The blue-side poses of paths, end to end, for the dashboard's preview.
   *
   * @param paths the paths; null ones are skipped
   * @return the poses
   */
  public static Pose2d[] poses(PathPlannerPath... paths) {
    List<Pose2d> poses = new ArrayList<>();
    for (PathPlannerPath path : paths) {
      if (path != null) poses.addAll(path.getPathPoses());
    }
    return poses.toArray(new Pose2d[0]);
  }
}
