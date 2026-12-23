package first.robot.v1_DoomSpiral.commands.autonomous;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDrive;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands.SwerveDriveCommands;
import first.robot.shared.commands.DriveCommands;
import first.robot.shared.subsystems.intake.Intake;
import first.robot.v1_DoomSpiral.V1_DoomSpiralConstants;
import first.robot.v1_DoomSpiral.V1_DoomSpiralRobotState;
import first.robot.v1_DoomSpiral.commands.V1_DoomSpiralCompositeCommands;
import first.robot.v1_DoomSpiral.subsystems.intake.V1_DoomSpiralIntakeConstants;
import first.robot.v1_DoomSpiral.subsystems.shooter.V1_DoomSpiralShooter;
import first.robot.v1_DoomSpiral.subsystems.spindexer.V1_DoomSpiralSpindexer;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Trench Simple, on either side: start at the trench, run {@code V1_SIMPLE} intaking, score, and
 * once {@link V1_DoomSpiralAutoPaths#GO_BACK_TRIGGER} fires, return to the neutral zone if the
 * dashboard asks.
 */
public class V1_DoomSpiralAutoTrenchSimple {
  private static boolean RETURN_TO_MID = false;

  /** The blue-side starting poses, from the Choreo LEFT/RIGHT_TRENCH_SIMPLE trajectories. */
  private static final Pose2d LEFT_START =
      new Pose2d(4.441253185272217, 7.693458557128906, Rotation2d.fromDegrees(-90.0));

  private static final Pose2d RIGHT_START =
      new Pose2d(4.441253185272217, 0.4065414428710934, Rotation2d.fromDegrees(90.0));

  /**
   * Builds a Trench Simple auto.
   *
   * @param right whether the auto runs on the right side, which mirrors its paths
   */
  public static Command getAutoRoutine(
      SwerveDrive drive,
      Intake intake,
      V1_DoomSpiralShooter shooter,
      V1_DoomSpiralSpindexer spindexer,
      LoggedNetworkBoolean returnToMid,
      boolean right) {
    PathPlannerPath simple = V1_DoomSpiralAutoPaths.load("V1_SIMPLE", right);
    PathPlannerPath returnPath = V1_DoomSpiralAutoPaths.load("V1_RETURN", right);

    V1_DoomSpiralAutoPaths.GO_BACK_TRIGGER.onTrue(
        Commands.runOnce(() -> RETURN_TO_MID = returnToMid.get()));

    return Commands.sequence(

        // Reset the RETURN_TO_MID flag

        Commands.runOnce(() -> RETURN_TO_MID = false),

        // Set the inital pose

        V1_DoomSpiralAutoPaths.resetPose(right ? RIGHT_START : LEFT_START),

        // Deploy the intake

        intake
            .deploy()
            .alongWith(
                intake.setOverrideRollerVoltage(V1_DoomSpiralIntakeConstants.INTAKE_VOLTAGE)),

        // Follow the path

        simple != null
            ? AutoBuilder.followPath(simple)
                .alongWith(
                    V1_DoomSpiralCompositeCommands.stopShooterCommand(shooter, spindexer),
                    intake.collect())
            : Commands.print("V1_SIMPLE path unavailable, skipping"),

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

  /** The poses of a Trench Simple auto's path, for the dashboard's preview. */
  public static Pose2d[] getTrajectory(boolean right) {
    return V1_DoomSpiralAutoPaths.poses(V1_DoomSpiralAutoPaths.load("V1_SIMPLE", right));
  }
}
