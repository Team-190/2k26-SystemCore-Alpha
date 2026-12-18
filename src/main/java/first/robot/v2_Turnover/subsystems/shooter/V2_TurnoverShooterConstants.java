package first.robot.v2_Turnover.subsystems.shooter;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.characterization.CharacterizationConfig;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.control.constraints.AngularVelocityConstraints;
import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.FollowerMotor;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.config.GravityType;
import edu.wpi.team190.gompeilib.io.motor.config.MotorAlignment;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorDirection;
import edu.wpi.team190.gompeilib.io.motor.config.NeutralMode;
import edu.wpi.team190.gompeilib.io.motor.config.SlotConfig;
import edu.wpi.team190.gompeilib.io.motor.config.SoftLimits;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.robot.common.homing.CurrentHoming;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import edu.wpi.team190.gompeilib.robot.mechanisms.flywheel.GenericFlywheelConstants;
import first.robot.FieldConstants;
import first.robot.shared.subsystems.turret.TurretConstants;
import first.robot.shared.subsystems.turret.TurretConstants.TurretAngleCalculation;
import first.robot.v2_Turnover.V2_TurnoverConstants;
import lombok.Getter;
import lombok.RequiredArgsConstructor;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Time;

public class V2_TurnoverShooterConstants {

  public static final AngularVelocity LEFT_TRENCH_SHOT_FLYWHEEL_SPEED =
      RotationsPerSecond.of(26.679);
  public static final Angle LEFT_TRENCH_SHOT_HOOD_ANGLE = Rotations.of(0.273);
  public static final Translation2d LEFT_TRENCH_SHOT_LOCATION =
      new Translation2d(
          FieldConstants.LeftTrench.openingTopLeft.getX(),
          FieldConstants.LeftTrench.openingTopLeft.getY() - FieldConstants.LeftTrench.width / 2);

  public static final AngularVelocity RIGHT_TRENCH_SHOT_FLYWHEEL_SPEED =
      RotationsPerSecond.of(27.980);
  public static final Angle RIGHT_TRENCH_SHOT_HOOD_ANGLE = Rotations.of(0.314);
  public static final Translation2d RIGHT_TRENCH_SHOT_LOCATION =
      new Translation2d(
          FieldConstants.RightTrench.openingTopLeft.getX(),
          FieldConstants.RightTrench.openingTopLeft.getY() - FieldConstants.RightTrench.width / 2);

  public static final AngularVelocity HUB_SHOT_FLYWHEEL_SPEED = RotationsPerSecond.of(23);
  public static final Angle HUB_SHOT_HOOD_ANGLE = Rotations.of(0);
  public static final Translation2d HUB_SHOT_LOCATION =
      new Translation2d(
          FieldConstants.LinesVertical.starting - Units.inchesToMeters(29.000 / 2),
          FieldConstants.LinesHorizontal.center); // Robot width: 29.000

  public static final AngularVelocity RIGHT_CORNER_SHOT_FLYWHEEL_SPEED = RotationsPerSecond.of(35);
  public static final Angle RIGHT_CORNER_SHOT_HOOD_ANGLE = Rotations.of(0.44);
  public static final Translation2d RIGHT_CORNER_SHOT_LOCATION =
      new Translation2d(Units.inchesToMeters(29.000 / 2), Units.inchesToMeters(29.000 / 2));

  public static final AngularVelocity LEFT_CORNER_SHOT_FLYWHEEL_SPEED = RotationsPerSecond.of(35);
  public static final Angle LEFT_CORNER_SHOT_HOOD_ANGLE = Rotations.of(0.440);
  public static final Translation2d LEFT_CORNER_SHOT_LOCATION =
      new Translation2d(
          Units.inchesToMeters(29.000 / 2),
          FieldConstants.fieldWidth - Units.inchesToMeters(29.000 / 2));

  public static final AngularVelocity TOWER_SHOT_FLYWHEEL_SPEED = RotationsPerSecond.of(26.49);
  public static final Angle TOWER_SHOT_HOOD_ANGLE = Degrees.of(0.267);
  public static final Translation2d TOWER_SHOT_LOCATION =
      new Translation2d(
          FieldConstants.Tower.frontFaceX + Units.inchesToMeters(29.000 / 2),
          FieldConstants.LinesHorizontal.center);

  public static final double HOOD_TUCK_TIME = 0.5; // seconds

  private static final double FLYWHEEL_GEAR_RATIO = 28.0 / 26.0;
  private static final DCMotor FLYWHEEL_GEARBOX = DCMotor.getKrakenX60Foc(4);

  public static final GenericFlywheelConstants SHOOT_CONSTANTS =
      GenericFlywheelConstants.builder()
          .withMotor(
              MotorConfig.builder()
                  .withCanId(21)
                  .withBus(V2_TurnoverConstants.MECHANISM_BUS)
                  .withDirection(MotorDirection.CLOCKWISE_POSITIVE)
                  .withNeutralMode(NeutralMode.COAST)
                  .withCurrentLimits(
                      CurrentLimits.builder()
                          .withSupplyCurrentLimit(Amps.of(60.0))
                          .withStatorCurrentLimit(Amps.of(80.0))
                          .build())
                  .withGearRatio(FLYWHEEL_GEAR_RATIO)
                  .withEnableFOC(true)
                  .withFollower(new FollowerMotor(23, MotorAlignment.ALIGNED))
                  .withFollower(new FollowerMotor(22, MotorAlignment.OPPOSED))
                  .withFollower(new FollowerMotor(24, MotorAlignment.OPPOSED))
                  .build())
          .withVoltageGains(
              Gains.angularVelocity(Volts)
                  .withPrefix("Shooter/Flywheel/Voltage")
                  .withKP(VoltsPerRotationPerSecond.ofNative(0.5))
                  .withKS(Volts.of(0.23467))
                  .withKV(VoltsPerRotationPerSecond.ofNative(0.12959))
                  .withKA(VoltsPerRotationPerSecondSquared.ofNative(0.0084495))
                  .build())
          .withCurrentGains(
              Gains.angularVelocity(Amps)
                  .withPrefix("Shooter/Flywheel/Torque")
                  .withKP(AmpsPerRotationPerSecond.ofNative(15))
                  .withKS(Amps.of(3.6))
                  .withKV(AmpsPerRotationPerSecond.ofNative(0.003))
                  .build())
          .withFlywheelGearbox(FLYWHEEL_GEARBOX)
          // The characterized voltage plant. Its kV matches the motor model per rotation per
          // second.
          .withPlant(
              PlantCharacterization.voltage()
                  .withKS(Volts.of(0.23467))
                  .withKV(VoltsPerRotationPerSecond.ofNative(0.12959))
                  .withKA(VoltsPerRotationPerSecondSquared.ofNative(0.0084495))
                  .build())
          // Velocity goals aren't profiled, so only the tolerance is used. The old robot had no
          // max velocity or acceleration; these are DoomSpiral's.
          .withConstraints(
              AngularVelocityConstraints.builder()
                  .withPrefix("Shooter/Flywheel")
                  .withMaxVelocity(RadiansPerSecond.of(1000))
                  .withMaxAcceleration(RadiansPerSecondPerSecond.of(1000))
                  .withGoalTolerance(RadiansPerSecond.of(15))
                  .build())
          .withVelocityOffsetStep(RadiansPerSecond.of(5))
          .withVoltageOffsetStep(Volts.of(0.25))
          .withVoltageCharacterization(
              CharacterizationConfig.voltage()
                  .withPrefix("Shooter/Flywheel/Characterization/Voltage")
                  .withRampRate(VoltsPerSecond.ofNative(0.5))
                  .withStepOutput(Volts.of(8))
                  .withQuasistaticTimeout(Seconds.of(20))
                  .withDynamicTimeout(Seconds.of(10))
                  .withSettleTime(Seconds.of(5))
                  .build())
          .withCurrentCharacterization(
              CharacterizationConfig.current()
                  .withPrefix("Shooter/Flywheel/Characterization/Torque")
                  .withRampRate(AmpsPerSecond.ofNative(5))
                  .withStepOutput(Amps.of(40))
                  .withQuasistaticTimeout(Seconds.of(10))
                  .withDynamicTimeout(Seconds.of(10))
                  .withSettleTime(Seconds.of(10))
                  .build())
          .build();

  public static final Angle HOOD_MIN_ANGLE = Degrees.of(0.3);
  public static final Angle HOOD_MAX_ANGLE = Degrees.of(27.5);
  private static final double HOOD_GEAR_RATIO = (18.0 / 12.0) * (28.0 / 8.0) * (324.0 / 14.0);
  private static final DCMotor HOOD_GEARBOX = DCMotor.getKrakenX44Foc(1);

  public static final ArmConstants HOOD_CONSTANTS =
      ArmConstants.builder()
          .withMotor(
              MotorConfig.builder()
                  .withCanId(20)
                  .withBus(V2_TurnoverConstants.MECHANISM_BUS)
                  .withDirection(MotorDirection.COUNTER_CLOCKWISE_POSITIVE)
                  .withNeutralMode(NeutralMode.BRAKE)
                  .withCurrentLimits(new CurrentLimits(40, 20))
                  .withSoftLimits(SoftLimits.between(HOOD_MIN_ANGLE, HOOD_MAX_ANGLE))
                  .withGearRatio(HOOD_GEAR_RATIO)
                  // The gains the Talon ran, per hood rotation
                  .withSlot(
                      GainSlot.ZERO,
                      SlotConfig.position(
                          Gains.angularPosition(Volts)
                              .withPrefix("Shooter/Hood")
                              .withKP(VoltsPerRotation.ofNative(1050))
                              .withKD(VoltsPerRotationPerSecond.ofNative(30))
                              .withKS(Volts.of(0.42216))
                              .withKV(VoltsPerRotationPerSecond.ofNative(11.141))
                              .withKA(VoltsPerRotationPerSecondSquared.ofNative(0.20086))
                              .build()))
                  .build())
          .withArmParameters(
              ArmConstants.ArmParameters.builder()
                  .withArmGearbox(HOOD_GEARBOX)
                  .withMinAngle(HOOD_MIN_ANGLE)
                  .withMaxAngle(HOOD_MAX_ANGLE)
                  // The characterized plant. Its kV matches the motor model per rotation per
                  // second.
                  .withPlant(
                      PlantCharacterization.voltage()
                          .withKS(Volts.of(0.42216))
                          .withKV(VoltsPerRotationPerSecond.ofNative(11.141))
                          .withKA(VoltsPerRotationPerSecondSquared.ofNative(0.20086))
                          .build())
                  .build())
          .withConstraints(
              AngularPositionConstraints.builder()
                  .withPrefix("Shooter/Hood")
                  .withMaxVelocity(RadiansPerSecond.of(400))
                  .withMaxAcceleration(RadiansPerSecondPerSecond.of(100))
                  .withGoalTolerance(Degrees.of(1.0))
                  .build())
          .withCharacterization(
              CharacterizationConfig.voltage()
                  .withPrefix("Shooter/Hood/Characterization")
                  .withRampRate(VoltsPerSecond.ofNative(0.75))
                  .withStepOutput(Volts.of(3))
                  .withQuasistaticTimeout(Seconds.of(3))
                  .withDynamicTimeout(Seconds.of(2))
                  .withSettleTime(Seconds.of(1))
                  .build())
          .withPositionOffsetStep(Degrees.of(0.5))
          .withVoltageOffsetStep(Volts.of(0.5))
          .build();

  /** Drive back into the hard stop at 1 V until it pushes with 15 A, then call that 0°. */
  public static final CurrentHoming.Config<AngleUnit> HOOD_HOMING =
      new CurrentHoming.Config<>(
          CurrentHoming.Output.volts(Volts.of(-1.0)),
          Amps.of(15.0),
          Seconds.of(0.0),
          Degrees.of(0.0));

  /** How long hood homing can run before it gives up. */
  public static final Time HOOD_HOMING_TIMEOUT = Seconds.of(3.0);

  public static final Angle TURRET_MIN_ANGLE = Degrees.of(0);
  public static final Angle TURRET_MAX_ANGLE = Degrees.of(615);
  private static final double TURRET_GEAR_RATIO = (54.0 / 8.0) * (86.0 / 10.0);
  private static final DCMotor TURRET_GEARBOX = DCMotor.getKrakenX60Foc(1);

  public static final TurretConstants TURRET_CONSTANTS =
      TurretConstants.builder()
          .withArm(
              ArmConstants.builder()
                  .withMotor(
                      MotorConfig.builder()
                          .withCanId(25)
                          .withBus(V2_TurnoverConstants.MECHANISM_BUS)
                          .withDirection(MotorDirection.COUNTER_CLOCKWISE_POSITIVE)
                          .withNeutralMode(NeutralMode.BRAKE)
                          .withCurrentLimits(new CurrentLimits(30, 30))
                          .withSoftLimits(SoftLimits.between(TURRET_MIN_ANGLE, TURRET_MAX_ANGLE))
                          .withGearRatio(TURRET_GEAR_RATIO)
                          .withEnableFOC(true)
                          // The gains the Talon ran, per turret rotation, with the cosine gravity
                          // it was given
                          .withSlot(
                              GainSlot.ZERO,
                              SlotConfig.position(
                                  Gains.angularPosition(Volts)
                                      .withPrefix("Turret")
                                      .withKP(VoltsPerRotation.ofNative(250))
                                      .withKD(VoltsPerRotationPerSecond.ofNative(2.5))
                                      .withKS(Volts.of(0.29684))
                                      .withKV(VoltsPerRotationPerSecond.ofNative(6.7445))
                                      .withKA(VoltsPerRotationPerSecondSquared.ofNative(0.10718))
                                      .withKG(Volts.of(0.067749))
                                      .build(),
                                  GravityType.COSINE))
                          .build())
                  .withArmParameters(
                      ArmConstants.ArmParameters.builder()
                          .withArmGearbox(TURRET_GEARBOX)
                          .withMinAngle(TURRET_MIN_ANGLE)
                          .withMaxAngle(TURRET_MAX_ANGLE)
                          // The characterized plant. Its kV matches the motor model per rotation
                          // per second. A turret has no gravity, so the characterized kG is left
                          // out.
                          .withPlant(
                              PlantCharacterization.voltage()
                                  .withKS(Volts.of(0.29684))
                                  .withKV(VoltsPerRotationPerSecond.ofNative(6.7445))
                                  .withKA(VoltsPerRotationPerSecondSquared.ofNative(0.10718))
                                  .build())
                          .build())
                  // Only unwrapping and zeroing are profiled. The old robot gave Motion Magic 50
                  // and
                  // 250 meant as radians, which the Talon read as 50 rot/s and 250 rot/s², far past
                  // the turret's ~1.7 rot/s free speed and the ~7 rot/s² its 30 A stator limit can
                  // stop it with, so the profile did nothing and a 360° unwrap rang around its
                  // goal. These are what the turret can follow.
                  .withConstraints(
                      AngularPositionConstraints.builder()
                          .withPrefix("Turret")
                          .withMaxVelocity(RotationsPerSecond.of(1.5))
                          .withMaxAcceleration(RotationsPerSecondPerSecond.of(5))
                          .withGoalTolerance(Degrees.of(5))
                          .build())
                  .withCharacterization(
                      CharacterizationConfig.voltage()
                          .withPrefix("Turret/Characterization")
                          .withRampRate(VoltsPerSecond.ofNative(1))
                          .withStepOutput(Volts.of(3))
                          .withQuasistaticTimeout(Seconds.of(4))
                          .withDynamicTimeout(Seconds.of(2))
                          .withSettleTime(Seconds.of(1))
                          .build())
                  .withVoltageOffsetStep(Volts.of(0.5))
                  .withPositionOffsetStep(Degrees.of(1.0))
                  .build())
          .withRobotToTurretTransform(V2_TurnoverConstants.ROBOT_TO_SHOOTER_TRANSFORM)
          .withAimingFeedforwardGains(
              Gains.angularPosition(Volts)
                  .withPrefix("Turret/Aiming")
                  .withKS(Volts.of(0.5))
                  .withKV(VoltsPerRadianPerSecond.ofNative(0.1))
                  .withKA(VoltsPerRadianPerSecondSquared.ofNative(0.025))
                  .build())
          .withTurretAngleCalculation(
              TurretAngleCalculation.builder()
                  .withGear0ToothCount(86)
                  .withGear1ToothCount(13)
                  .withGear2ToothCount(14)
                  .build())
          .build();

  public enum ShooterGoal {
    SCORE,
    FEED,
    STOW,
    FIXED_SHOTS,
    OVERRIDE_TURRET,
    OVERRIDE_HOOD,
    OVERRIDE_FLYWHEEL,
    SYSID,
    ZERO,
    IDLE
  }

  @RequiredArgsConstructor
  @Getter
  public enum ShooterState {
    MOVING,
    STATIONARY
  }
}
