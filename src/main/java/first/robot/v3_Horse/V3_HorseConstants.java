package first.robot.v3_Horse;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Hertz;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.team190.gompeilib.characterization.CharacterizationConfig;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.control.constraints.LinearConstraints;
import edu.wpi.team190.gompeilib.io.base.CANBusId;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraMount;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import edu.wpi.team190.gompeilib.io.phoenix.CANBuses;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDriveConstants;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveDriveConstants.DriveConfig;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveModuleConfig;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.phoenix.SwerveModuleConstantsConversions;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.VisionCameraConfig;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.VisionCoprocessorConfig;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.VisionStdDevs;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.limelight.VisionCoprocessorConfigLimelight;
import edu.wpi.team190.gompeilib.tuning.GompeiTunables;
import java.util.List;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.CurrentUnit;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.LinearVelocityUnit;

public class V3_HorseConstants {
  public static final CANBusId DRIVE_BUS = CANBuses.toCANBusId(V3_HorseTunerConstants.kCANBus);

  private static final DCMotor DRIVE_MOTOR = DCMotor.getKrakenX60Foc(1);
  private static final DCMotor TURN_MOTOR = DCMotor.getKrakenX44Foc(1);

  public static final DriveConfig DRIVE_CONFIG =
      new DriveConfig(
          DRIVE_BUS,
          V3_HorseTunerConstants.DrivetrainConstants.Pigeon2Id,
          V3_HorseTunerConstants.kSpeedAt12Volts.in(MetersPerSecond),
          V3_HorseTunerConstants.kWheelRadius.in(Meters),
          DRIVE_MOTOR,
          TURN_MOTOR,
          module(V3_HorseTunerConstants.FrontLeft),
          module(V3_HorseTunerConstants.FrontRight),
          module(V3_HorseTunerConstants.BackLeft),
          module(V3_HorseTunerConstants.BackRight),
          SwerveModuleConstantsConversions.toOutputType(
              V3_HorseTunerConstants.kDriveClosedLoopOutput),
          SwerveModuleConstantsConversions.toOutputType(
              V3_HorseTunerConstants.kSteerClosedLoopOutput),
          Units.inchesToMeters(34.25), // width
          Units.inchesToMeters(32.25), // length
          0.0,
          0.0,
          0.0,
          0.0,
          2.0);

  // Tuner X gains are per wheel (or module) rotation, in the output its closed-loop type uses.
  public static final Gains<?, AngularVelocityUnit, AngularVelocityUnit> DRIVE_GAINS =
      SwerveModuleConstantsConversions.toVelocityGains(
          "Drive/Teleoperated/Drive",
          V3_HorseTunerConstants.driveGains,
          V3_HorseTunerConstants.kDriveClosedLoopOutput);

  public static final Gains<?, AngleUnit, AngularVelocityUnit> TURN_GAINS =
      SwerveModuleConstantsConversions.toPositionGains(
          "Drive/Teleoperated/Turn",
          V3_HorseTunerConstants.steerGains,
          V3_HorseTunerConstants.kSteerClosedLoopOutput);

  public static final Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit>
      TRANSLATION_AUTO_GAINS = // TODO: Use Real Value
      Gains.linearPosition(MetersPerSecond)
              .withPrefix("Drive/Auto/Translation")
              .withKP(MetersPerSecondPerMeter.ofNative(5.0))
              .withKD(MetersPerSecondPerMetersPerSecond.ofNative(0.0))
              .build();

  public static final Gains<AngularVelocityUnit, AngleUnit, AngularVelocityUnit>
      ROTATION_AUTO_GAINS = // TODO: Use Real Value
      Gains.builder(RadiansPerSecond, Radians, RadiansPerSecond)
              .withPrefix("Drive/Auto/Rotation")
              .withKP(RadiansPerSecondPerRadian.ofNative(5.0))
              .withKD(RadiansPerSecondPerRadiansPerSecond.ofNative(0.0))
              .build();

  public static final Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit>
      AUTO_ALIGN_X_GAINS = // TODO: Use Real Value
      Gains.linearPosition(MetersPerSecond)
              .withPrefix("Drive/Auto Align/X")
              .withKP(MetersPerSecondPerMeter.ofNative(3.0))
              .withKD(MetersPerSecondPerMetersPerSecond.ofNative(0.15))
              .build();

  public static final LinearConstraints AUTO_ALIGN_X_CONSTRAINTS = // TODO: Use Real Value
      LinearConstraints.builder()
          .withPrefix("Drive/Auto Align/X")
          .withMaxVelocity(MetersPerSecond.of(2.5))
          .withMaxAcceleration(MetersPerSecondPerSecond.of(4.0))
          .withGoalTolerance(Meters.of(0.03))
          .build();

  public static final Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit>
      AUTO_ALIGN_Y_GAINS = // TODO: Use Real Value
      Gains.linearPosition(MetersPerSecond)
              .withPrefix("Drive/Auto Align/Y")
              .withKP(MetersPerSecondPerMeter.ofNative(3.0))
              .withKD(MetersPerSecondPerMetersPerSecond.ofNative(0.15))
              .build();

  public static final LinearConstraints AUTO_ALIGN_Y_CONSTRAINTS = // TODO: Use Real Value
      LinearConstraints.builder()
          .withPrefix("Drive/Auto Align/Y")
          .withMaxVelocity(MetersPerSecond.of(2.5))
          .withMaxAcceleration(MetersPerSecondPerSecond.of(4.0))
          .withGoalTolerance(Meters.of(0.05))
          .build();

  public static final Gains<AngularVelocityUnit, AngleUnit, AngularVelocityUnit>
      AUTO_ALIGN_THETA_GAINS = // TODO: Use Real Value
      Gains.builder(RadiansPerSecond, Radians, RadiansPerSecond)
              .withPrefix("Drive/Auto Align/Theta")
              .withKP(RadiansPerSecondPerRadian.ofNative(6.5))
              .withKD(RadiansPerSecondPerRadiansPerSecond.ofNative(0.2))
              .build();

  public static final AngularPositionConstraints
      AUTO_ALIGN_THETA_CONSTRAINTS = // TODO: Use Real Value
      AngularPositionConstraints.builder()
              .withPrefix("Drive/Auto Align/Theta")
              .withMaxVelocity(RadiansPerSecond.of(Math.PI))
              .withMaxAcceleration(RadiansPerSecondPerSecond.of(4 * Math.PI))
              .withGoalTolerance(Degrees.of(0.5))
              .build();

  public static final SwerveDriveConstants.AutoAlignConstants
      AUTO_ALIGN_CONSTANTS = // TODO: Use Real Value
      SwerveDriveConstants.AutoAlignConstants.builder()
              .withXGains(AUTO_ALIGN_X_GAINS)
              .withXConstraints(AUTO_ALIGN_X_CONSTRAINTS)
              .withYGains(AUTO_ALIGN_Y_GAINS)
              .withYConstraints(AUTO_ALIGN_Y_CONSTRAINTS)
              .withRotationGains(AUTO_ALIGN_THETA_GAINS)
              .withRotationConstraints(AUTO_ALIGN_THETA_CONSTRAINTS)
              .withLinearThreshold(
                  GompeiTunables.value("Drive/Auto Align/Position Threshold", Inches.of(0.25)))
              .withAngularThreshold(
                  GompeiTunables.value("Drive/Auto Align/Angular Threshold", Radians.of(0.25)))
              .build();

  // The drive closes its loop in torque current, so it's characterized in amps. Every leg drives
  // the
  // robot straight until it times out, so the timeouts are short: give it room.
  public static final CharacterizationConfig<CurrentUnit> DRIVE_CHARACTERIZATION =
      CharacterizationConfig.current()
          .withPrefix("Drive/Characterization")
          .withRampRate(AmpsPerSecond.ofNative(4))
          .withStepOutput(Amps.of(20))
          .withQuasistaticTimeout(Seconds.of(4))
          .withDynamicTimeout(Seconds.of(1))
          .withSettleTime(Seconds.of(2))
          .build();

  public static final double ODOMETRY_FREQUENCY = 250.0;
  public static final double DRIVER_DEADBAND = 0.1;
  public static final double OPERATOR_DEADBAND = 0.1;

  /**
   * Converts one module's Tuner X constants, publishing positions at {@link #ODOMETRY_FREQUENCY}.
   */
  private static SwerveModuleConfig module(
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          constants) {
    return SwerveModuleConstantsConversions.toModuleConfig(
        constants,
        DRIVE_BUS,
        Hertz.of(ODOMETRY_FREQUENCY),
        Seconds.of(0.02),
        DRIVE_MOTOR,
        TURN_MOTOR);
  }

  public static final SwerveDriveConstants DRIVE_CONSTANTS = // TODO: Use Real Value
      SwerveDriveConstants.builder()
          .withDriveConfig(DRIVE_CONFIG)
          .withDriveGains(DRIVE_GAINS)
          .withTurnGains(TURN_GAINS)
          .withAutoTranslationGains(TRANSLATION_AUTO_GAINS)
          .withAutoRotationGains(ROTATION_AUTO_GAINS)
          .withAutoAlignConstants(AUTO_ALIGN_CONSTANTS)
          .withOdometryFrequency(ODOMETRY_FREQUENCY)
          .withDriverDeadband(DRIVER_DEADBAND)
          .withOperatorDeadband(OPERATOR_DEADBAND)
          .build();

  /** The pipeline every Limelight runs: AprilTags in slot 0. */
  private static final List<CameraPipeline> LIMELIGHT_PIPELINES =
      List.of(new CameraPipeline.Stored("AprilTags", 0, PipelineType.FIDUCIAL));

  public static final VisionCoprocessorConfig LIMELIGHT_SHOOTER =
      VisionCoprocessorConfigLimelight.of(
          VisionCameraConfig.builder()
              .withCamera(
                  MonocularCameraConfig.builder()
                      .withName("limelight-shooter")
                      .withMount(
                          new CameraMount.Fixed(
                              Pose3d.ZERO.transformBy(
                                  new Transform3d(
                                      -0.321,
                                      0,
                                      0.391,
                                      new Rotation3d(
                                          Units.degreesToRadians(0),
                                          Units.degreesToRadians(-20),
                                          Units.degreesToRadians(180))))))
                      .withPipelines(LIMELIGHT_PIPELINES)
                      .withRewindEnabled(true)
                      .build())
              .withStdDevs(new VisionStdDevs(0.05, 10.0, 0.05))
              .build());

  public static final VisionCoprocessorConfig LIMELIGHT_LEFT =
      VisionCoprocessorConfigLimelight.of(
          VisionCameraConfig.builder()
              .withCamera(
                  MonocularCameraConfig.builder()
                      .withName("limelight-left")
                      .withMount(
                          new CameraMount.Fixed(
                              Pose3d.ZERO.transformBy(
                                  new Transform3d(
                                      -0.016925,
                                      0.343076,
                                      0.209285,
                                      new Rotation3d(
                                          Units.degreesToRadians(0),
                                          Units.degreesToRadians(-30),
                                          Units.degreesToRadians(90))))))
                      .withPipelines(LIMELIGHT_PIPELINES)
                      .withRewindEnabled(true)
                      .build())
              .withStdDevs(new VisionStdDevs(0.05, 10.0, 0.05))
              .build());

  public static final double AUTO_CORRECTION_THRESHOLD_METERS = 0.2;
}
