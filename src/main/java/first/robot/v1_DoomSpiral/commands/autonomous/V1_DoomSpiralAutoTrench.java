package first.robot.v1_DoomSpiral.commands.autonomous;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDrive;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands.SwerveDriveCommands;
import first.robot.shared.commands.AdjustPathCommand.PathAdjustmentMode;
import first.robot.shared.commands.DriveCommands;
import first.robot.shared.subsystems.intake.Intake;
import first.robot.v1_DoomSpiral.V1_DoomSpiralConstants;
import first.robot.v1_DoomSpiral.V1_DoomSpiralRobotState;
import first.robot.v1_DoomSpiral.commands.V1_DoomSpiralCompositeCommands;
import first.robot.v1_DoomSpiral.subsystems.intake.V1_DoomSpiralIntakeConstants;
import first.robot.v1_DoomSpiral.subsystems.shooter.V1_DoomSpiralShooter;
import first.robot.v1_DoomSpiral.subsystems.spindexer.V1_DoomSpiralSpindexer;
import java.util.function.Supplier;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.geometry.Pose2d;

/**
 * The trench autos (Anti Bucks, Simple Crosses and Anti Bucks Crosses, on either side): run the
 * trench path intaking, score, and once {@link V1_DoomSpiralAutoPaths#GO_BACK_TRIGGER} fires,
 * return to the neutral zone if the dashboard asks.
 */
public class V1_DoomSpiralAutoTrench {
  private static boolean RETURN_TO_MID = false;

  /**
   * Builds a trench auto.
   *
   * @param pathName the trench path, such as {@code V1_LEFT_TRENCH_ANTI_BUCKS}
   * @param right whether the auto runs on the right side, which mirrors the return path
   */
  public static Command getAutoRoutine(
      SwerveDrive drive,
      Intake intake,
      V1_DoomSpiralShooter shooter,
      V1_DoomSpiralSpindexer spindexer,
      LoggedNetworkBoolean returnToMid,
      Supplier<PathAdjustmentMode[]> pathAdjustmentModeSupplier,
      String pathName,
      boolean right) {
    PathPlannerPath trench = V1_DoomSpiralAutoPaths.load(pathName, false);
    PathPlannerPath returnPath = V1_DoomSpiralAutoPaths.load("V1_RETURN", right);
    if (trench == null) {
      return Commands.print(pathName + " path unavailable, skipping");
    }

    V1_DoomSpiralAutoPaths.GO_BACK_TRIGGER.onTrue(
        Commands.runOnce(() -> RETURN_TO_MID = returnToMid.get()));

    return Commands.sequence(

        // Reset the RETURN_TO_MID flag

        Commands.runOnce(() -> RETURN_TO_MID = false),

        // Set the inital pose

        V1_DoomSpiralAutoPaths.resetPose(V1_DoomSpiralAutoPaths.startPose(trench)),

        // Deploy the intake

        intake
            .deploy()
            .alongWith(
                intake.setOverrideRollerVoltage(V1_DoomSpiralIntakeConstants.INTAKE_VOLTAGE)),

        // Follow the path

        V1_DoomSpiralAutoPaths.followAndCorrect(trench, pathAdjustmentModeSupplier),

        // Stop drive

        Commands.runOnce(() -> drive.stop()),

        // Stop the intake and align the shooter in parallel

        V1_DoomSpiralCompositeCommands.scoreCommand(shooter, intake, spindexer)
            .alongWith(
                DriveCommands.aimAt(
                    drive,
                    V1_DoomSpiralConstants.DRIVE_CONSTANTS,
                    V1_DoomSpiralRobotState::getHeading,
                    V1_DoomSpiralRobotState::getRobotToHubAngle),
                Commands.sequence(Commands.waitSeconds(3.0), intake.agitate()))
            .until(() -> RETURN_TO_MID),
        returnPath != null
            ? AutoBuilder.followPath(returnPath)
                .alongWith(
                    V1_DoomSpiralCompositeCommands.stopShooterCommand(shooter, spindexer),
                    intake.collect())
            : Commands.print("V1_RETURN path unavailable, skipping"),
        SwerveDriveCommands.stop(drive));
  }

  /** The poses of a trench auto's trench path, for the dashboard's preview. */
  public static Pose2d[] getTrajectory(String pathName) {
    return V1_DoomSpiralAutoPaths.poses(V1_DoomSpiralAutoPaths.load(pathName, false));
  }
}
