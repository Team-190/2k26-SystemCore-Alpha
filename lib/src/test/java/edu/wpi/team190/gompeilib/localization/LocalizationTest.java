package edu.wpi.team190.gompeilib.localization;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.robot.subsystems.vision.data.VisionMultiTxTyObservation;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.data.VisionPoseObservation;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;

public class LocalizationTest {
  @Test
  public void testLocalization() {
    FieldTag tag1 = new FieldTag(1, new Pose3d(1.0, 2.0, 3.0, new Rotation3d()));
    FieldZone zone = new FieldZone(Set.of(tag1));

    SwerveDriveKinematics kinematics =
        new SwerveDriveKinematics(
            new Translation2d(0.5, 0.5),
            new Translation2d(0.5, -0.5),
            new Translation2d(-0.5, 0.5),
            new Translation2d(-0.5, -0.5));

    Localization loc = new Localization(List.of(zone), kinematics);

    loc.resetPose(new Pose2d(1.0, 2.0, new Rotation2d()));
    assertEquals(new Pose2d(1.0, 2.0, new Rotation2d()), loc.getEstimatedPose(zone));
    assertEquals(new Rotation2d(), loc.getHeading());

    SwerveModulePosition[] modulePositions =
        new SwerveModulePosition[] {
          new SwerveModulePosition(0.0, new Rotation2d()),
          new SwerveModulePosition(0.0, new Rotation2d()),
          new SwerveModulePosition(0.0, new Rotation2d()),
          new SwerveModulePosition(0.0, new Rotation2d())
        };
    loc.addOdometryObservation(1.0, new Rotation2d(), modulePositions);

    VisionPoseObservation poseObs =
        new VisionPoseObservation(
            new Pose2d(1.1, 2.1, new Rotation2d()),
            Set.of(1),
            1.1,
            org.wpilib.math.linalg.VecBuilder.fill(0.1, 0.1, 0.1));
    loc.addPoseObservations(List.of(poseObs));

    // Test filtering out NaN poses
    VisionPoseObservation nanPoseObs =
        new VisionPoseObservation(
            new Pose2d(Double.NaN, 2.1, new Rotation2d()),
            Set.of(1),
            1.1,
            org.wpilib.math.linalg.VecBuilder.fill(0.1, 0.1, 0.1));
    loc.addPoseObservations(List.of(nanPoseObs));

    VisionMultiTxTyObservation txTyObs =
        new VisionMultiTxTyObservation(
            1,
            new double[] {0.1, 0.1, 0.1, 0.1},
            new double[] {0.2, 0.2, 0.2, 0.2},
            2.0,
            1.2,
            new Pose3d(1.0, 2.0, 0.5, new Rotation3d()));
    loc.addTxTyObservations(List.of(txTyObs));

    // Also get estimated pose for an unknown/empty zone to hit else branch
    FieldZone emptyZone = new FieldZone(Set.of());
    assertNotNull(loc.getEstimatedPose(emptyZone));
  }

  @Test
  public void testPosesWithoutTagsDontReachTheRegions() {
    FieldZone zone = new FieldZone(Set.of(new FieldTag(1, Pose3d.ZERO)));
    FieldZone unregisteredZone = new FieldZone(Set.of());
    Localization loc =
        new Localization(
            List.of(zone),
            new SwerveDriveKinematics(
                new Translation2d(0.5, 0.5),
                new Translation2d(0.5, -0.5),
                new Translation2d(-0.5, 0.5),
                new Translation2d(-0.5, -0.5)));
    SwerveModulePosition[] modulePositions = {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };
    loc.addOdometryObservation(1.0, Rotation2d.ZERO, modulePositions);

    loc.addPoseObservations(List.of(poseAtOneMeter(Set.of())));
    assertEquals(0.0, loc.getEstimatedPose(zone).getX(), 1e-9);
    // A zone without its own region reads the global estimator, which takes every pose
    assertEquals(0.5, loc.getEstimatedPose(unregisteredZone).getX(), 1e-9);

    loc.addPoseObservations(List.of(poseAtOneMeter(Set.of(1))));
    assertEquals(0.5, loc.getEstimatedPose(zone).getX(), 1e-9);
  }

  /** A vision pose at x = 1 m, trusted as much as odometry. */
  private static VisionPoseObservation poseAtOneMeter(Set<Integer> tagIds) {
    return new VisionPoseObservation(
        new Pose2d(1.0, 0.0, Rotation2d.ZERO),
        tagIds,
        1.0,
        org.wpilib.math.linalg.VecBuilder.fill(0.1, 0.1, 0.1));
  }
}
