package edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.commands.DriveCommandsTestSupport.TOLERANCE;
import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.control.constraints.LinearConstraints;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDrive;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDriveConstants.AutoAlignConstants;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.Logger;
import org.mockito.ArgumentCaptor;
import org.mockito.MockedStatic;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.TunableRegistry;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.LinearVelocityUnit;

public class AutoAlignTest extends GompeiLibTestBase {
  private MockedStatic<Logger> logger;
  private MockTunableBackend backend;
  private SwerveDrive drive;

  /** The simulated robot's field pose, moved by each commanded velocity. */
  private Pose2d pose;

  @Override
  protected boolean isTuningMode() {
    return true;
  }

  @BeforeEach
  public void setUp() {
    logger = mockStatic(Logger.class);
    TunableRegistry.reset();
    backend = new MockTunableBackend();
    TunableRegistry.registerBackend("", backend);
    pose = new Pose2d();
    drive = DriveCommandsTestSupport.drive();
    doAnswer(
            invocation -> {
              ChassisVelocities robotRelative = invocation.getArgument(0);
              ChassisVelocities field = robotRelative.toFieldRelative(pose.getRotation());
              double dt = loopPeriodSecs();
              pose =
                  new Pose2d(
                      pose.getX() + field.vx * dt,
                      pose.getY() + field.vy * dt,
                      pose.getRotation().plus(Rotation2d.fromRadians(field.omega * dt)));
              return null;
            })
        .when(drive)
        .runVelocity(any());
  }

  @AfterEach
  public void tearDown() {
    logger.close();
    TunableRegistry.reset();
  }

  private static Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit> translation(
      String prefix, double kP) {
    return Gains.linearPosition(MetersPerSecond)
        .withPrefix(prefix)
        .withKP(MetersPerSecondPerMeter.ofNative(kP))
        .build();
  }

  private static LinearConstraints linear(double maxAcceleration) {
    return LinearConstraints.builder()
        .withMaxVelocity(MetersPerSecond.of(2.0))
        .withMaxAcceleration(MetersPerSecondPerSecond.of(maxAcceleration))
        .withGoalTolerance(Meters.of(0.02))
        .build();
  }

  private static AutoAlignConstants constants(double xAcceleration, double yAcceleration) {
    return AutoAlignConstants.builder()
        .withXGains(translation("align/x", 3.0))
        .withXConstraints(linear(xAcceleration))
        .withYGains(translation("align/y", 3.0))
        .withYConstraints(linear(yAcceleration))
        .withRotationGains(DriveCommandsTestSupport.rotationGains("align/theta", 4.0))
        .withRotationConstraints(
            AngularPositionConstraints.builder()
                .withMaxVelocity(RadiansPerSecond.of(4.0))
                .withMaxAcceleration(RadiansPerSecondPerSecond.of(8.0))
                .withGoalTolerance(Degrees.of(2.0))
                .build())
        .withLinearThreshold(Tunable.create(Meters.of(0.01)))
        .withAngularThreshold(Tunable.create(Radians.of(0.01)))
        .build();
  }

  private AutoAlign autoAlign(Pose2d target, AtomicBoolean valid) {
    return new AutoAlign(drive, constants(4.0, 4.0), () -> pose, () -> target, valid::get);
  }

  @Test
  public void testDrivesToTheTargetPoseAndFinishes() {
    Pose2d target = new Pose2d(1.0, 0.5, Rotation2d.fromDegrees(90));
    AutoAlign command = autoAlign(target, new AtomicBoolean(true));
    assertTrue(command.getRequirements().contains(drive));

    command.initialize();
    int loops = 0;
    while (!command.isFinished() && loops < 2000) {
      command.execute();
      loops++;
    }
    command.end(false);

    assertTrue(command.isFinished(), "never finished");
    assertEquals(target.getX(), pose.getX(), 0.02);
    assertEquals(target.getY(), pose.getY(), 0.02);
    assertEquals(90.0, pose.getRotation().getDegrees(), 2.0);
    verify(drive).stop();
  }

  @Test
  public void testReadsTheTargetWhenItStarts() {
    Pose2d[] target = {new Pose2d(1, 0, Rotation2d.ZERO)};
    AutoAlign command =
        new AutoAlign(drive, constants(4.0, 4.0), () -> pose, () -> target[0], () -> true);
    command.initialize();
    target[0] = new Pose2d(-5, 0, Rotation2d.ZERO);
    command.execute();
    assertEquals(1.0, command.getTargetPose().getX(), TOLERANCE);
    assertTrue(pose.getX() > 0.0);
  }

  @Test
  public void testHoldsStillWhileAligningIsntPossible() {
    AtomicBoolean valid = new AtomicBoolean(false);
    AutoAlign command = autoAlign(new Pose2d(1, 1, Rotation2d.ZERO), valid);
    command.initialize();
    for (int i = 0; i < 10; i++) command.execute();

    ArgumentCaptor<ChassisVelocities> captor = ArgumentCaptor.forClass(ChassisVelocities.class);
    verify(drive, times(10)).runVelocity(captor.capture());
    for (ChassisVelocities speeds : captor.getAllValues()) {
      assertEquals(0.0, speeds.vx, TOLERANCE);
      assertEquals(0.0, speeds.vy, TOLERANCE);
      assertEquals(0.0, speeds.omega, TOLERANCE);
    }

    valid.set(true);
    command.execute();
    assertTrue(pose.getX() > 0.0);
  }

  @Test
  public void testEachAxisUsesItsOwnConstraints() {
    AutoAlign command =
        new AutoAlign(drive, constants(3.0, 5.0), () -> pose, () -> new Pose2d(), () -> true);
    assertEquals(3.0, command.getXController().getConstraints().maxAcceleration, TOLERANCE);
    assertEquals(5.0, command.getYController().getConstraints().maxAcceleration, TOLERANCE);
    assertEquals(8.0, command.getHeadingController().getConstraints().maxAcceleration, TOLERANCE);
  }

  @Test
  public void testRejectsAZeroAcceleration() {
    assertThrows(
        IllegalArgumentException.class,
        () -> new AutoAlign(drive, constants(0.0, 4.0), () -> pose, Pose2d::new, () -> true));
  }

  @Test
  public void testFollowsLiveGainEdits() {
    AutoAlign command = autoAlign(new Pose2d(), new AtomicBoolean(true));
    assertEquals(3.0, command.getXController().getP(), TOLERANCE);

    backend.setDouble("/align/x/Gains/kP (m per s per m)", 5.0);
    backend.setDouble("/align/y/Gains/kP (m per s per m)", 6.0);
    backend.setDouble("/align/theta/Gains/kP (rad per s per rad)", 7.0);
    TunableRegistry.update();
    assertEquals(5.0, command.getXController().getP(), TOLERANCE);
    assertEquals(6.0, command.getYController().getP(), TOLERANCE);
    assertEquals(7.0, command.getHeadingController().getP(), TOLERANCE);
  }

  @Test
  public void testIsntFinishedUntilEveryAxisIsAtItsGoal() {
    // Already at the target's x, but not its y
    AutoAlign sideways = autoAlign(new Pose2d(0, 1, Rotation2d.ZERO), new AtomicBoolean(true));
    sideways.initialize();
    sideways.execute();
    assertTrue(sideways.getXController().atGoal());
    assertFalse(sideways.isFinished());

    // Already at the target's translation, but not its heading
    pose = new Pose2d();
    AutoAlign turning =
        autoAlign(new Pose2d(0, 0, Rotation2d.fromDegrees(90)), new AtomicBoolean(true));
    turning.initialize();
    turning.execute();
    assertTrue(turning.getXController().atGoal());
    assertTrue(turning.getYController().atGoal());
    assertFalse(turning.isFinished());
  }
}
