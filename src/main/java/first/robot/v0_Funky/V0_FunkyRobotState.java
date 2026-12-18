package first.robot.v0_Funky;

import edu.wpi.team190.gompeilib.localization.FieldZone;
import edu.wpi.team190.gompeilib.localization.Localization;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.OdometrySample;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.data.VisionPoseObservation;
import first.robot.FieldConstants;
import first.robot.util.NTPrefixes;
import java.util.HashSet;
import java.util.List;
import lombok.Getter;
import lombok.Setter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.Units;

public class V0_FunkyRobotState {
  private static final Localization localization;
  private static final FieldZone globalZone;

  /** The robot's robot-relative velocity, as the drive measures it. */
  @Getter private static ChassisVelocities chassisVelocities;

  private static double robotYawVelocity;

  @Setter @Getter private static long headingUpdateTimestamp;
  @Setter @Getter private static boolean turretWrapping;

  static {
    globalZone = new FieldZone(new HashSet<>(FieldConstants.AprilTags.globalTags));

    localization =
        new Localization(
            List.of(globalZone), V0_FunkyConstants.DRIVE_CONSTANTS.driveConfig.kinematics());

    chassisVelocities = new ChassisVelocities();
  }

  public static void periodic(
      double robotYawVelocity,
      List<OdometrySample> odometrySamples,
      ChassisVelocities chassisVelocities) {
    V0_FunkyRobotState.robotYawVelocity = robotYawVelocity;
    V0_FunkyRobotState.chassisVelocities = chassisVelocities;

    for (OdometrySample sample : odometrySamples) {
      localization.addOdometryObservation(
          sample.timestamp(), sample.heading(), sample.modulePositions());
    }

    Logger.recordOutput(NTPrefixes.POSE_DATA + "Global Pose", getGlobalPose());
  }

  public static void addFieldLocalizerVisionMeasurement(List<VisionPoseObservation> observations) {
    if (Math.abs(robotYawVelocity) <= Units.degreesToRadians(120.0)) {
      localization.addPoseObservations(observations);
    }
  }

  public static void resetPose(Pose2d pose) {
    localization.resetPose(pose);
  }

  public static Rotation2d getHeading() {
    return localization.getHeading();
  }

  public static Pose2d getGlobalPose() {
    return localization.getEstimatedPose(globalZone);
  }
}
