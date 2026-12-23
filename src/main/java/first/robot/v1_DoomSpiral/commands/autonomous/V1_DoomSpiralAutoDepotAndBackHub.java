package first.robot.v1_DoomSpiral.commands.autonomous;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDrive;
import first.robot.shared.commands.DriveCommands;
import first.robot.shared.subsystems.intake.Intake;
import first.robot.v1_DoomSpiral.V1_DoomSpiralConstants;
import first.robot.v1_DoomSpiral.V1_DoomSpiralRobotState;
import first.robot.v1_DoomSpiral.commands.V1_DoomSpiralCompositeCommands;
import first.robot.v1_DoomSpiral.subsystems.intake.V1_DoomSpiralIntakeConstants;
import first.robot.v1_DoomSpiral.subsystems.shooter.V1_DoomSpiralShooter;
import first.robot.v1_DoomSpiral.subsystems.spindexer.V1_DoomSpiralSpindexer;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.math.geometry.Pose2d;

public class V1_DoomSpiralAutoDepotAndBackHub {
  public static Command getAutoRoutine(
      SwerveDrive drive,
      Intake intake,
      V1_DoomSpiralShooter shooter,
      V1_DoomSpiralSpindexer spindexer) {

    PathPlannerPath DEPOT_AND_BACK_HUB_PATH_1 =
        V1_DoomSpiralAutoPaths.load("V1_DEPOT_AND_XXX_PATH_1", false);
    PathPlannerPath DEPOT_AND_BACK_HUB_PATH_2 =
        V1_DoomSpiralAutoPaths.load("V1_DEPOT_AND_BACK_HUB_PATH_2", false);
    if (DEPOT_AND_BACK_HUB_PATH_1 == null || DEPOT_AND_BACK_HUB_PATH_2 == null) {
      return Commands.print("Depot And Back Hub paths unavailable, skipping");
    }

    RobotModeTriggers.autonomous()
        .negate()
        .onTrue(
            Commands.parallel(
                    V1_DoomSpiralCompositeCommands.stopShooterCommand(shooter, spindexer),
                    intake.stopRollerOverride(),
                    intake.deploy())
                .ignoringDisable(true));

    return Commands.sequence(

        // Set the inital pose

        V1_DoomSpiralAutoPaths.resetPose(
            V1_DoomSpiralAutoPaths.startPose(DEPOT_AND_BACK_HUB_PATH_1)),

        // Deploy the intake

        intake
            .deploy()
            .alongWith(
                intake.setOverrideRollerVoltage(V1_DoomSpiralIntakeConstants.INTAKE_VOLTAGE)),

        // Follow the path

        AutoBuilder.followPath(DEPOT_AND_BACK_HUB_PATH_1),
        // As with Choreo, this corrects toward the end of path 2, not path 1
        V1_DoomSpiralAutoPaths.correctToEnd(DEPOT_AND_BACK_HUB_PATH_2),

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
                intake.agitate())
            .withTimeout(9.0),
        intake
            .deploy()
            .alongWith(
                V1_DoomSpiralCompositeCommands.stopShooterCommand(shooter, spindexer),
                intake.setOverrideRollerVoltage(V1_DoomSpiralIntakeConstants.INTAKE_VOLTAGE)),
        AutoBuilder.followPath(DEPOT_AND_BACK_HUB_PATH_2));
  }

  /** The poses of both paths, for the dashboard's preview. */
  public static Pose2d[] getTrajectory() {
    return V1_DoomSpiralAutoPaths.poses(
        V1_DoomSpiralAutoPaths.load("V1_DEPOT_AND_XXX_PATH_1", false),
        V1_DoomSpiralAutoPaths.load("V1_DEPOT_AND_BACK_HUB_PATH_2", false));
  }
}
