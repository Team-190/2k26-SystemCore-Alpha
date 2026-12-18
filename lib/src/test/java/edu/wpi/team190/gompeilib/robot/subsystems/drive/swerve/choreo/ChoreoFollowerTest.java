package edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.choreo;

import static edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands.DriveCommandsTestSupport.TOLERANCE;
import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

import choreo.trajectory.SwerveSample;
import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDrive;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDriveConstants;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDriveConstantsTest;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands.DriveCommandsTestSupport;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.Logger;
import org.mockito.ArgumentCaptor;
import org.mockito.MockedStatic;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.LinearVelocityUnit;

public class ChoreoFollowerTest extends GompeiLibTestBase {
  private MockedStatic<Logger> logger;
  private SwerveDrive drive;
  private SwerveDriveConstants constants;
  private Pose2d pose;

  @BeforeEach
  public void setUp() {
    logger = mockStatic(Logger.class);
    drive = DriveCommandsTestSupport.drive();
    constants = DriveCommandsTestSupport.constants();
    pose = new Pose2d();
  }

  @AfterEach
  public void tearDown() {
    logger.close();
  }

  private static SwerveSample sample(
      double x, double y, double heading, double vx, double vy, double omega) {
    return new SwerveSample(0, x, y, heading, vx, vy, omega, 0, 0, 0, null, null);
  }

  private ChoreoFollower follower() {
    return new ChoreoFollower(drive, constants, () -> pose, p -> pose = p);
  }

  private ChassisVelocities lastVelocities() {
    ArgumentCaptor<ChassisVelocities> captor = ArgumentCaptor.forClass(ChassisVelocities.class);
    verify(drive, atLeastOnce()).runVelocity(captor.capture());
    return captor.getValue();
  }

  @Test
  public void testFollowsTheSamplesVelocityWhenOnIt() {
    follower().follow(sample(0, 0, 0, 1.5, -0.5, 0.25));

    ChassisVelocities velocities = lastVelocities();
    assertEquals(1.5, velocities.vx, TOLERANCE);
    assertEquals(-0.5, velocities.vy, TOLERANCE);
    assertEquals(0.25, velocities.omega, TOLERANCE);
  }

  @Test
  public void testCorrectsTowardTheSamplesPoseWithTheDrivesAutoGains() {
    // The drive's auto gains are kP 1 on translation and rotation
    follower().follow(sample(2, -1, 0.5, 0, 0, 0));

    ChassisVelocities velocities = lastVelocities().toFieldRelative(Rotation2d.fromRadians(0.5));
    assertEquals(2.0, velocities.vx, 1e-6);
    assertEquals(-1.0, velocities.vy, 1e-6);
    assertEquals(0.5, velocities.omega, 1e-6);
  }

  @Test
  public void testSwitchesGainsAndBack() {
    ChoreoFollower follower = follower();
    Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit> translation =
        SwerveDriveConstantsTest.translationGains(3.0, 0.0);
    Gains<AngularVelocityUnit, AngleUnit, AngularVelocityUnit> rotation =
        SwerveDriveConstantsTest.rotationGains(4.0, 0.0);

    follower.useGains(translation, rotation);
    follower.follow(sample(1, 0, 0.5, 0, 0, 0));
    ChassisVelocities withNew = lastVelocities().toFieldRelative(Rotation2d.fromRadians(0.5));
    assertEquals(3.0, withNew.vx, 1e-6);
    assertEquals(2.0, withNew.omega, 1e-6);

    follower.useDriveGains();
    follower.follow(sample(1, 0, 0.5, 0, 0, 0));
    ChassisVelocities withDrive = lastVelocities().toFieldRelative(Rotation2d.fromRadians(0.5));
    assertEquals(1.0, withDrive.vx, 1e-6);
    assertEquals(0.5, withDrive.omega, 1e-6);
  }

  @Test
  public void testAutoFactoryDrivesThisFollower() {
    assertNotNull(follower().getAutoFactory());
  }

  /** Fires a gains set's change listeners as a tuning edit would. */
  private static void notifyChanged(Gains<?, ?, ?> gains) throws Exception {
    var lastNotified = Gains.class.getDeclaredField("lastNotifiedValues");
    lastNotified.setAccessible(true);
    lastNotified.set(gains, null);
    var notify = Gains.class.getDeclaredMethod("notifyListeners");
    notify.setAccessible(true);
    notify.invoke(gains);
  }

  @Test
  public void testOnlyTheGainsInUseApplyTheirEdits() throws Exception {
    ChoreoFollower follower = follower();
    Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit> translation =
        SwerveDriveConstantsTest.translationGains(3.0, 0.0);
    Gains<AngularVelocityUnit, AngleUnit, AngularVelocityUnit> rotation =
        SwerveDriveConstantsTest.rotationGains(4.0, 0.0);
    follower.useGains(translation, rotation);
    // Using the same set again changes nothing
    follower.useGains(translation, rotation);

    // Edits to the drive's gains, not in use, leave the follower alone
    notifyChanged(constants.autoTranslationGains);
    notifyChanged(constants.autoRotationGains);
    // Edits to the gains in use apply
    notifyChanged(translation);
    notifyChanged(rotation);

    follower.follow(sample(1, 0, 0.5, 0, 0, 0));
    ChassisVelocities velocities = lastVelocities().toFieldRelative(Rotation2d.fromRadians(0.5));
    assertEquals(3.0, velocities.vx, 1e-6);
    assertEquals(2.0, velocities.omega, 1e-6);
  }
}
