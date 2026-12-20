package first.robot.v2_Turnover;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.wpilib.units.Units.*;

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
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.CurrentUnit;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.LinearVelocityUnit;

public class V2_TurnoverConstants {

  public static final Transform3d ROBOT_TO_SHOOTER_TRANSFORM =
      new Transform3d(
          -.017463, -.163513, .371475, new Rotation3d(0.0, 0.0, Units.degreesToRadians(180)));

  public static final Transform2d ROBOT_TO_SHOOTER_TRANSFORM_2D =
      new Transform2d(-.017463, -.163513, Rotation2d.fromDegrees(90.0));
  public static final Transform3d SHOOTER_TO_LIMELIGHT_TRANSFORM =
      new Transform3d(.015672, -.149274, .170432, new Rotation3d(0.0, .580224, 0.0));

  /**
   * The bus the mechanisms were on, the roboRIO's CAN bus on the old robot. TODO: the SystemCore
   * port it's wired to.
   */
  public static final CANBusId MECHANISM_BUS = CANBusId.port(CANPort.CAN_S0);

  public static final CANBusId DRIVE_BUS = CANBuses.toCANBusId(V2_TurnoverTunerConstants.kCANBus);

  private static final DCMotor DRIVE_MOTOR = DCMotor.getKrakenX60Foc(1);
  private static final DCMotor TURN_MOTOR = DCMotor.getKrakenX44Foc(1);

  /** Drive feedforward characterization, in torque current like the drive's closed loop. */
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

  public static final DriveConfig DRIVE_CONFIG =
      new DriveConfig(
          DRIVE_BUS,
          V2_TurnoverTunerConstants.DrivetrainConstants.Pigeon2Id,
          V2_TurnoverTunerConstants.kSpeedAt12Volts.in(MetersPerSecond),
          V2_TurnoverTunerConstants.kWheelRadius.in(Meters),
          DRIVE_MOTOR,
          TURN_MOTOR,
          module(V2_TurnoverTunerConstants.FrontLeft),
          module(V2_TurnoverTunerConstants.FrontRight),
          module(V2_TurnoverTunerConstants.BackLeft),
          module(V2_TurnoverTunerConstants.BackRight),
          SwerveModuleConstantsConversions.toOutputType(
              V2_TurnoverTunerConstants.kDriveClosedLoopOutput),
          SwerveModuleConstantsConversions.toOutputType(
              V2_TurnoverTunerConstants.kSteerClosedLoopOutput),
          Units.inchesToMeters(37.5), // width
          Units.inchesToMeters(28.5), // length
          67.0, // mass, kilograms
          0.0, // track width
          7.897, // MOI
          60.0, // module current limit
          2.0); // wheel COF

  // Tuner X gains are per wheel (or module) rotation, in the output its closed-loop type uses.
  public static final Gains<?, AngularVelocityUnit, AngularVelocityUnit> DRIVE_GAINS =
      SwerveModuleConstantsConversions.toVelocityGains(
          "Drive/Teleoperated/Drive",
          V2_TurnoverTunerConstants.driveGains,
          V2_TurnoverTunerConstants.kDriveClosedLoopOutput);

  public static final Gains<?, AngleUnit, AngularVelocityUnit> TURN_GAINS =
      SwerveModuleConstantsConversions.toPositionGains(
          "Drive/Teleoperated/Turn",
          V2_TurnoverTunerConstants.steerGains,
          V2_TurnoverTunerConstants.kSteerClosedLoopOutput);

  public static final Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit>
      TRANSLATION_AUTO_GAINS =
          Gains.linearPosition(MetersPerSecond)
              .withPrefix("Drive/Auto/Translation")
              .withKP(MetersPerSecondPerMeter.ofNative(5.0))
              .withKD(MetersPerSecondPerMetersPerSecond.ofNative(0.0))
              .build();

  public static final Gains<AngularVelocityUnit, AngleUnit, AngularVelocityUnit>
      ROTATION_AUTO_GAINS =
          Gains.builder(RadiansPerSecond, Radians, RadiansPerSecond)
              .withPrefix("Drive/Auto/Rotation")
              .withKP(RadiansPerSecondPerRadian.ofNative(5.0))
              .withKD(RadiansPerSecondPerRadiansPerSecond.ofNative(0.0))
              .build();

  public static final Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit>
      AUTO_ALIGN_X_GAINS =
          Gains.linearPosition(MetersPerSecond)
              .withPrefix("Drive/Auto Align/X")
              .withKP(MetersPerSecondPerMeter.ofNative(3.0))
              .withKD(MetersPerSecondPerMetersPerSecond.ofNative(0.15))
              .build();

  public static final LinearConstraints AUTO_ALIGN_X_CONSTRAINTS =
      LinearConstraints.builder()
          .withPrefix("Drive/Auto Align/X")
          .withMaxVelocity(MetersPerSecond.of(2.5))
          // The old auto align had no acceleration limit; this is high enough never to bind
          .withMaxAcceleration(MetersPerSecondPerSecond.of(100.0))
          .withGoalTolerance(Meters.of(0.03))
          .build();

  public static final Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit>
      AUTO_ALIGN_Y_GAINS =
          Gains.linearPosition(MetersPerSecond)
              .withPrefix("Drive/Auto Align/Y")
              .withKP(MetersPerSecondPerMeter.ofNative(3.0))
              .withKD(MetersPerSecondPerMetersPerSecond.ofNative(0.15))
              .build();

  public static final LinearConstraints AUTO_ALIGN_Y_CONSTRAINTS =
      LinearConstraints.builder()
          .withPrefix("Drive/Auto Align/Y")
          .withMaxVelocity(MetersPerSecond.of(2.5))
          // The old auto align had no acceleration limit; this is high enough never to bind
          .withMaxAcceleration(MetersPerSecondPerSecond.of(100.0))
          .withGoalTolerance(Meters.of(0.05))
          .build();

  public static final Gains<AngularVelocityUnit, AngleUnit, AngularVelocityUnit>
      AUTO_ALIGN_THETA_GAINS =
          Gains.builder(RadiansPerSecond, Radians, RadiansPerSecond)
              .withPrefix("Drive/Auto Align/Theta")
              .withKP(RadiansPerSecondPerRadian.ofNative(2.0 * Math.PI))
              .withKD(RadiansPerSecondPerRadiansPerSecond.ofNative(0.05))
              .build();

  public static final AngularPositionConstraints AUTO_ALIGN_THETA_CONSTRAINTS =
      AngularPositionConstraints.builder()
          .withPrefix("Drive/Auto Align/Theta")
          .withMaxVelocity(RadiansPerSecond.of(Math.PI))
          // The old heading lock had no acceleration limit; this is high enough never to bind
          .withMaxAcceleration(RadiansPerSecondPerSecond.of(1000.0))
          .withGoalTolerance(Degrees.of(0.5))
          .build();

  public static final SwerveDriveConstants.AutoAlignConstants AUTO_ALIGN_CONSTANTS =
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

  public static final SwerveDriveConstants DRIVE_CONSTANTS =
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

  public static final VisionCoprocessorConfig LIMELIGHT_LEFT = // CLIMBER
      VisionCoprocessorConfigLimelight.of(
          VisionCameraConfig.builder()
              .withCamera(
                  MonocularCameraConfig.builder()
                      .withName("limelight-left")
                      .withMount(
                          new CameraMount.Fixed(
                              Pose3d.ZERO.transformBy(
                                  new Transform3d(
                                      -0.275571 + Units.inchesToMeters(2.3125),
                                      0.305,
                                      0.443327,
                                      Rotation3d.ZERO
                                          .rotateBy(
                                              new Rotation3d(0, Units.degreesToRadians(17.114), 0))
                                          .rotateBy(
                                              new Rotation3d(0, 0, Units.degreesToRadians(134)))))))
                      .withPipelines(LIMELIGHT_PIPELINES)
                      .withRewindEnabled(true)
                      .build())
              .withStdDevs(new VisionStdDevs(0.05, 0.05, 0.05))
              .build());

  public static final VisionCoprocessorConfig LIMELIGHT_RIGHT = // SHOOTER
      VisionCoprocessorConfigLimelight.of(
          VisionCameraConfig.builder()
              .withCamera(
                  MonocularCameraConfig.builder()
                      .withName("limelight-right")
                      .withMount(
                          new CameraMount.Fixed(
                              Pose3d.ZERO.transformBy(
                                  new Transform3d(
                                      -.202,
                                      -.326,
                                      .456,
                                      Rotation3d.ZERO
                                          .rotateBy(
                                              new Rotation3d(0, Units.degreesToRadians(20.0), 0))
                                          .rotateBy(
                                              new Rotation3d(
                                                  0, 0, Units.degreesToRadians(207.9627321)))))))
                      .withPipelines(LIMELIGHT_PIPELINES)
                      .withRewindEnabled(true)
                      .build())
              .withStdDevs(new VisionStdDevs(0.05, 0.05, 0.05))
              .build());
  public static final VisionCoprocessorConfig LIMELIGHT_INTAKE =
      VisionCoprocessorConfigLimelight.of(
          VisionCameraConfig.builder()
              .withCamera(
                  MonocularCameraConfig.builder()
                      .withName("limelight-intake")
                      .withMount(
                          new CameraMount.Fixed(
                              Pose3d.ZERO.transformBy(
                                  new Transform3d(
                                      Inches.of(-7.176137),
                                      Inches.of(6.540012),
                                      Inches.of(20.459907),
                                      new Rotation3d(
                                          0.0, Units.degreesToRadians(90 - 57.826644), 0)))))
                      .withPipelines(LIMELIGHT_PIPELINES)
                      .withRewindEnabled(true)
                      .build())
              .withStdDevs(new VisionStdDevs(0.05, 0.05, 0.05))
              .build());
  public static final double AUTO_CORRECTION_THRESHOLD_METERS = 0.5;
}
