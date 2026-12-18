package first.robot.v1_DoomSpiral.subsystems.shooter;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.characterization.CharacterizationConfig;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.control.constraints.AngularVelocityConstraints;
import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.FollowerMotor;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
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
import first.robot.v1_DoomSpiral.V1_DoomSpiralConstants;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Time;

public class V1_DoomSpiralShooterConstants {

  public static final AngularVelocity TRENCH_SHOT_FLYWHEEL_SPEED = RadiansPerSecond.of(420.0);
  public static final Angle TRENCH_SHOT_HOOD_ANGLE = Degrees.of(20.0);

  public static final AngularVelocity HUB_SHOT_FLYWHEEL_SPEED = RadiansPerSecond.of(350);
  public static final Angle HUB_SHOT_HOOD_ANGLE = Degrees.of(5.0);

  public static final AngularVelocity TOWER_SHOT_FLYWHEEL_SPEED = RadiansPerSecond.of(402.00);
  public static final Angle TOWER_SHOT_HOOD_ANGLE = Degrees.of(18.5);

  private static final double FLYWHEEL_GEAR_RATIO = 28.0 / 24.0;
  private static final DCMotor FLYWHEEL_GEARBOX = DCMotor.getKrakenX60Foc(2);

  public static final GenericFlywheelConstants SHOOT_CONSTANTS =
      GenericFlywheelConstants.builder()
          .withMotor(
              MotorConfig.builder()
                  .withCanId(31)
                  .withBus(V1_DoomSpiralConstants.MECHANISM_BUS)
                  .withDirection(MotorDirection.COUNTER_CLOCKWISE_POSITIVE)
                  .withNeutralMode(NeutralMode.COAST)
                  .withCurrentLimits(
                      CurrentLimits.builder()
                          .withSupplyCurrentLimit(Amps.of(60.0))
                          .withStatorCurrentLimit(Amps.of(80.0))
                          .build())
                  .withGearRatio(FLYWHEEL_GEAR_RATIO)
                  .withEnableFOC(true)
                  .withFollower(new FollowerMotor(30, MotorAlignment.OPPOSED))
                  .build())
          .withVoltageGains(
              Gains.angularVelocity(Volts)
                  .withPrefix("Shooter/Flywheel/Voltage")
                  .withKP(VoltsPerRotationPerSecond.ofNative(0.5))
                  .withKS(Volts.of(0.21467))
                  .withKV(VoltsPerRotationPerSecond.ofNative(0.14015))
                  .withKA(VoltsPerRotationPerSecondSquared.ofNative(0.0045447))
                  .build())
          .withCurrentGains(
              Gains.angularVelocity(Amps)
                  .withPrefix("Shooter/Flywheel/Torque")
                  .withKP(AmpsPerRotationPerSecond.ofNative(10))
                  .withKD(AmpsPerRotationPerSecondSquared.ofNative(0.1))
                  .withKS(Amps.of(2.25))
                  .withKV(AmpsPerRotationPerSecond.ofNative(0.067114))
                  .withKA(AmpsPerRotationPerSecondSquared.ofNative(0.11882))
                  .build())
          .withFlywheelGearbox(FLYWHEEL_GEARBOX)
          // The characterized voltage plant
          .withPlant(
              PlantCharacterization.voltage()
                  .withKS(Volts.of(0.21467))
                  .withKV(VoltsPerRotationPerSecond.ofNative(0.14015))
                  .withKA(VoltsPerRotationPerSecondSquared.ofNative(0.0045447))
                  .build())
          .withConstraints(
              AngularVelocityConstraints.builder()
                  .withPrefix("Shooter/Flywheel")
                  .withMaxVelocity(RadiansPerSecond.of(1000))
                  .withMaxAcceleration(RadiansPerSecondPerSecond.of(1000))
                  .withGoalTolerance(RadiansPerSecond.of(5))
                  .build())
          .withVelocityOffsetStep(RadiansPerSecond.of(10))
          .withVoltageOffsetStep(Volts.of(1))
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

  private static final Angle HOOD_MIN_ANGLE = Degrees.of(2);
  private static final Angle HOOD_MAX_ANGLE = Degrees.of(20);
  private static final double HOOD_GEAR_RATIO = (36.0 / 12.0) * (24.0 / 18.0) * (296.0 / 14.0);
  private static final DCMotor HOOD_GEARBOX = DCMotor.getKrakenX44Foc(1);

  public static final ArmConstants HOOD_CONSTANTS =
      ArmConstants.builder()
          .withMotor(
              MotorConfig.builder()
                  .withCanId(32)
                  .withBus(V1_DoomSpiralConstants.MECHANISM_BUS)
                  .withDirection(MotorDirection.COUNTER_CLOCKWISE_POSITIVE)
                  .withNeutralMode(NeutralMode.BRAKE)
                  .withCurrentLimits(new CurrentLimits(40, 30))
                  .withSoftLimits(SoftLimits.between(HOOD_MIN_ANGLE, HOOD_MAX_ANGLE))
                  .withGearRatio(HOOD_GEAR_RATIO)
                  // The gains the Talon ran, per hood rotation
                  .withSlot(
                      GainSlot.ZERO,
                      SlotConfig.position(
                          Gains.angularPosition(Volts)
                              .withPrefix("Shooter/Hood")
                              .withKP(VoltsPerRotation.ofNative(600))
                              .withKD(VoltsPerRotationPerSecond.ofNative(2))
                              .withKS(Volts.of(0.32492))
                              .withKV(VoltsPerRotationPerSecond.ofNative(1.406))
                              .build()))
                  .build())
          .withArmParameters(
              ArmConstants.ArmParameters.builder()
                  .withArmGearbox(HOOD_GEARBOX)
                  .withMinAngle(HOOD_MIN_ANGLE)
                  .withMaxAngle(HOOD_MAX_ANGLE)
                  // The characterized kS and kV. The kV matches the motor model per radian per
                  // second, so it was characterized in radians. No kA was measured; the motor
                  // model's stands in.
                  .withPlant(
                      PlantCharacterization.ofInertia(
                              HOOD_GEARBOX, HOOD_GEAR_RATIO, KilogramSquareMeters.of(0.0001))
                          .withKS(Volts.of(0.32492))
                          .withKV(VoltsPerRadianPerSecond.ofNative(1.406))
                          .build())
                  .build())
          .withConstraints(
              AngularPositionConstraints.builder()
                  .withPrefix("Shooter/Hood")
                  .withMaxVelocity(RadiansPerSecond.of(200))
                  .withMaxAcceleration(RadiansPerSecondPerSecond.of(1000))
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

  /** Drive back into the hard stop at 1 V until it pushes with 40 A, then call that 0°. */
  public static final CurrentHoming.Config<AngleUnit> HOOD_HOMING =
      new CurrentHoming.Config<>(
          CurrentHoming.Output.volts(Volts.of(-1.0)),
          Amps.of(40.0),
          Seconds.of(0.0),
          Degrees.of(0.0));

  /** How long hood homing can run before it gives up. */
  public static final Time HOOD_HOMING_TIMEOUT = Seconds.of(3.0);

  public static Transform2d SHOOTER_POSE =
      new Transform2d(-0.015, 0.255299, Rotation2d.fromDegrees(-90.0));

  public enum HoodGoal {
    SCORE,
    FEED,
    STOW,
    OVERRIDE
  }
}
