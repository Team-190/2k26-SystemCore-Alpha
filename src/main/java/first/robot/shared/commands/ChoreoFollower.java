package first.robot.shared.commands;

import static org.wpilib.units.Units.*;

import choreo.auto.AutoFactory;
import choreo.trajectory.SwerveSample;
import edu.wpi.team190.gompeilib.GompeiLib;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDrive;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDriveConstants;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.Set;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.LinearVelocityUnit;

/**
 * Follows Choreo trajectories with a {@link SwerveDrive}: each sample's velocity, plus PID on its
 * field position and heading, using the drive's auto gains. GompeiLib's drive follows only
 * PathPlanner paths until there's a ChoreoLib 2027 build it can depend on.
 */
public class ChoreoFollower {
  private final SwerveDrive drive;
  private final Supplier<Pose2d> robotPoseSupplier;

  private final PIDController xController;
  private final PIDController yController;
  private final PIDController headingController;

  private final AutoFactory autoFactory;

  private final Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit> driveTranslationGains;
  private final Gains<AngularVelocityUnit, AngleUnit, AngularVelocityUnit> driveRotationGains;

  private Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit> translationGains;
  private Gains<AngularVelocityUnit, AngleUnit, AngularVelocityUnit> rotationGains;

  /** The gains already listened to, so switching back and forth adds no listeners. */
  private final Set<Gains<?, ?, ?>> listening = Collections.newSetFromMap(new IdentityHashMap<>());

  /**
   * Creates a follower.
   *
   * @param drive the drive
   * @param driveConstants the drive's constants, for its auto gains
   * @param robotPoseSupplier the robot's field pose
   * @param resetPoseConsumer resets the robot's field pose
   */
  public ChoreoFollower(
      SwerveDrive drive,
      SwerveDriveConstants driveConstants,
      Supplier<Pose2d> robotPoseSupplier,
      Consumer<Pose2d> resetPoseConsumer) {
    this.drive = drive;
    this.robotPoseSupplier = robotPoseSupplier;

    double period = GompeiLib.getLoopPeriod();
    xController = new PIDController(0.0, 0.0, 0.0, period);
    yController = new PIDController(0.0, 0.0, 0.0, period);
    headingController = new PIDController(0.0, 0.0, 0.0, period);
    headingController.enableContinuousInput(-Math.PI, Math.PI);

    driveTranslationGains = driveConstants.autoTranslationGains;
    driveRotationGains = driveConstants.autoRotationGains;
    useDriveGains();

    autoFactory = new AutoFactory(robotPoseSupplier, resetPoseConsumer, this::follow, true, drive);
  }

  /**
   * Follows with other gains until {@link #useDriveGains} or the next call. Tuning either set
   * applies while it's in use.
   *
   * @param translation the gains on field position
   * @param rotation the gains on heading
   */
  public void useGains(
      Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit> translation,
      Gains<AngularVelocityUnit, AngleUnit, AngularVelocityUnit> rotation) {
    if (translation != translationGains) {
      translationGains = translation;
      setTranslationGains(translation);
      if (listening.add(translation)) {
        translation.onChange(
            g -> {
              if (g == translationGains) setTranslationGains(g);
            });
      }
    }
    if (rotation != rotationGains) {
      rotationGains = rotation;
      setRotationGains(rotation);
      if (listening.add(rotation)) {
        rotation.onChange(
            g -> {
              if (g == rotationGains) setRotationGains(g);
            });
      }
    }
  }

  /** Follows with the drive's auto gains again. */
  public void useDriveGains() {
    useGains(driveTranslationGains, driveRotationGains);
  }

  /** The factory for Choreo routines and trajectory commands that drive this follower. */
  public AutoFactory getAutoFactory() {
    return autoFactory;
  }

  /**
   * Drives toward a trajectory sample.
   *
   * @param sample the sample
   */
  public void follow(SwerveSample sample) {
    Pose2d pose = robotPoseSupplier.get();

    double xFeedback = xController.calculate(pose.getX(), sample.x);
    double yFeedback = yController.calculate(pose.getY(), sample.y);
    double headingFeedback =
        headingController.calculate(pose.getRotation().getRadians(), sample.heading);

    ChassisVelocities velocities =
        new ChassisVelocities(
                sample.vx + xFeedback, sample.vy + yFeedback, sample.omega + headingFeedback)
            .toRobotRelative(Rotation2d.fromRadians(sample.heading));

    drive.runVelocity(velocities);
    Logger.recordOutput("Auto/Choreo/Setpoint", sample.getPose());
    Logger.recordOutput(
        "Auto/Choreo/Heading Error",
        Rotation2d.fromRadians(sample.heading).minus(pose.getRotation()));
  }

  private void setTranslationGains(Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit> g) {
    double kP = g.getKP(MetersPerSecond.per(Meter));
    double kD = g.getKD(MetersPerSecond.per(MetersPerSecond));
    xController.setPID(kP, 0.0, kD);
    yController.setPID(kP, 0.0, kD);
  }

  private void setRotationGains(Gains<AngularVelocityUnit, AngleUnit, AngularVelocityUnit> g) {
    headingController.setPID(
        g.getKP(RadiansPerSecond.per(Radian)),
        0.0,
        g.getKD(RadiansPerSecond.per(RadiansPerSecond)));
  }
}
