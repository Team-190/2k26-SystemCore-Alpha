package first.robot.v0_Funky;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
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
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.LinearVelocityUnit;

public class V0_FunkyConstants {
  /**
   * The bus the mechanisms were on, the roboRIO's CAN bus on the old robot. TODO: the SystemCore
   * port it's wired to.
   */
  public static final CANBusId MECHANISM_BUS = CANBusId.port(CANPort.CAN_S0);

  public static final CANBusId DRIVE_BUS = CANBuses.toCANBusId(V0_FunkyTunerConstants.kCANBus);

  private static final DCMotor DRIVE_MOTOR = DCMotor.getKrakenX60Foc(1);
  private static final DCMotor TURN_MOTOR = DCMotor.getKrakenX60Foc(1);

  public static final double ODOMETRY_FREQUENCY = 250.0;
  public static final double DRIVER_DEADBAND = 0.1;
  public static final double OPERATOR_DEADBAND = 0.1;
  public static final double TRIGGER_DEADBAND = 0.05;

  public static final double SHOOTER_VOLTAGE = 12.0;
  public static final double FEEDER_VOLTAGE = 6.0;

  public static final DriveConfig DRIVE_CONFIG =
      new DriveConfig(
          DRIVE_BUS,
          V0_FunkyTunerConstants.DrivetrainConstants.Pigeon2Id,
          V0_FunkyTunerConstants.kSpeedAt12Volts.in(MetersPerSecond),
          V0_FunkyTunerConstants.kWheelRadius.in(Meters),
          DRIVE_MOTOR,
          TURN_MOTOR,
          module(V0_FunkyTunerConstants.FrontLeft),
          module(V0_FunkyTunerConstants.FrontRight),
          module(V0_FunkyTunerConstants.BackLeft),
          module(V0_FunkyTunerConstants.BackRight),
          SwerveModuleConstantsConversions.toOutputType(
              V0_FunkyTunerConstants.kDriveClosedLoopOutput),
          SwerveModuleConstantsConversions.toOutputType(
              V0_FunkyTunerConstants.kSteerClosedLoopOutput),
          Units.inchesToMeters(34.5), // width
          Units.inchesToMeters(34.5), // length
          67.0, // mass, kilograms
          0.0, // track width
          7.897, // MOI
          60.0, // module current limit
          2.0); // wheel COF

  // Tuner X gains are per wheel (or module) rotation, in the output its closed-loop type uses.
  public static final Gains<?, AngularVelocityUnit, AngularVelocityUnit> DRIVE_GAINS =
      SwerveModuleConstantsConversions.toVelocityGains(
          "Drive/Teleoperated/Drive",
          V0_FunkyTunerConstants.driveGains,
          V0_FunkyTunerConstants.kDriveClosedLoopOutput);

  public static final Gains<?, AngleUnit, AngularVelocityUnit> TURN_GAINS =
      SwerveModuleConstantsConversions.toPositionGains(
          "Drive/Teleoperated/Turn",
          V0_FunkyTunerConstants.steerGains,
          V0_FunkyTunerConstants.kSteerClosedLoopOutput);

  public static final Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit>
      TRANSLATION_AUTO_GAINS =
          Gains.linearPosition(MetersPerSecond)
              .withPrefix("Drive/Auto/Translation")
              .withKP(MetersPerSecondPerMeter.ofNative(0.0))
              .withKD(MetersPerSecondPerMetersPerSecond.ofNative(0.0))
              .build();

  public static final Gains<AngularVelocityUnit, AngleUnit, AngularVelocityUnit>
      ROTATION_AUTO_GAINS =
          Gains.builder(RadiansPerSecond, Radians, RadiansPerSecond)
              .withPrefix("Drive/Auto/Rotation")
              .withKP(RadiansPerSecondPerRadian.ofNative(0.0))
              .withKD(RadiansPerSecondPerRadiansPerSecond.ofNative(0.0))
              .build();

  public static final Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit>
      AUTO_ALIGN_X_GAINS =
          Gains.linearPosition(MetersPerSecond)
              .withPrefix("Drive/Auto Align/X")
              .withKP(MetersPerSecondPerMeter.ofNative(0.0))
              .withKD(MetersPerSecondPerMetersPerSecond.ofNative(0.0))
              .build();

  public static final LinearConstraints AUTO_ALIGN_X_CONSTRAINTS =
      LinearConstraints.builder()
          .withPrefix("Drive/Auto Align/X")
          .withMaxVelocity(MetersPerSecond.of(0.0))
          .withMaxAcceleration(MetersPerSecondPerSecond.of(0.0))
          .withGoalTolerance(Meters.of(0.0))
          .build();

  public static final Gains<LinearVelocityUnit, DistanceUnit, LinearVelocityUnit>
      AUTO_ALIGN_Y_GAINS =
          Gains.linearPosition(MetersPerSecond)
              .withPrefix("Drive/Auto Align/Y")
              .withKP(MetersPerSecondPerMeter.ofNative(0.0))
              .withKD(MetersPerSecondPerMetersPerSecond.ofNative(0.0))
              .build();

  public static final LinearConstraints AUTO_ALIGN_Y_CONSTRAINTS =
      LinearConstraints.builder()
          .withPrefix("Drive/Auto Align/Y")
          .withMaxVelocity(MetersPerSecond.of(0.0))
          .withMaxAcceleration(MetersPerSecondPerSecond.of(0.0))
          .withGoalTolerance(Meters.of(0.0))
          .build();

  public static final Gains<AngularVelocityUnit, AngleUnit, AngularVelocityUnit>
      AUTO_ALIGN_THETA_GAINS =
          Gains.builder(RadiansPerSecond, Radians, RadiansPerSecond)
              .withPrefix("Drive/Auto Align/Theta")
              .withKP(RadiansPerSecondPerRadian.ofNative(0.0))
              .withKD(RadiansPerSecondPerRadiansPerSecond.ofNative(0.0))
              .build();

  public static final AngularPositionConstraints AUTO_ALIGN_THETA_CONSTRAINTS =
      AngularPositionConstraints.builder()
          .withPrefix("Drive/Auto Align/Theta")
          .withMaxVelocity(RadiansPerSecond.of(0.0))
          .withMaxAcceleration(RadiansPerSecondPerSecond.of(0.0))
          .withGoalTolerance(Radians.of(0.0))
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

  public static final VisionCoprocessorConfig LIMELIGHT =
      VisionCoprocessorConfigLimelight.of(
          VisionCameraConfig.builder()
              .withCamera(
                  MonocularCameraConfig.builder()
                      .withName("limelight-right")
                      .withMount(
                          new CameraMount.Fixed(
                              Pose3d.ZERO.transformBy(
                                  new Transform3d(
                                      Inches.of(11.25),
                                      Inches.of(0.0),
                                      Inches.of(13.3),
                                      new Rotation3d(0.0, 0.6974, 0.0)))))
                      .withPipelines(LIMELIGHT_PIPELINES)
                      .withRewindEnabled(false)
                      .build())
              .withStdDevs(new VisionStdDevs(0.05, 10.0, 0.05))
              .build());
}
