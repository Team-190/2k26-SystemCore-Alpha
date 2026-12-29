package first.robot.v3_Horse.subsystems.shooter;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.characterization.CharacterizationConfig;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.control.constraints.AngularVelocityConstraints;
import edu.wpi.team190.gompeilib.io.base.CANBusId;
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
import edu.wpi.team190.gompeilib.io.motor.config.TorqueCurrentLimits;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.robot.common.homing.CurrentHoming;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import edu.wpi.team190.gompeilib.robot.mechanisms.flywheel.GenericFlywheelConstants;
import edu.wpi.team190.gompeilib.tuning.GompeiTunables;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.tunable.Tunable;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Time;

public class V3_HorseShooterConstants {

  public static final Tunable<Current> SHOOTER_FEEDFORWARD =
      GompeiTunables.value("Shooter/Feedforward", Amps.of(40));

  public static final GenericFlywheelConstants SHOOT_CONSTANTS =
      GenericFlywheelConstants.builder()
          .withMotor(
              MotorConfig.builder()
                  .withCanId(41)
                  .withBus(CANBusId.port(CANPort.CAN_S4))
                  .withDirection(MotorDirection.CLOCKWISE_POSITIVE)
                  .withNeutralMode(NeutralMode.COAST)
                  .withCurrentLimits(
                      CurrentLimits.builder()
                          .withSupplyCurrentLimit(Amps.of(40.0))
                          .withStatorCurrentLimit(Amps.of(60.0))
                          .build())
                  // Never brake the flywheel with reverse torque current
                  .withTorqueCurrentLimits(
                      new TorqueCurrentLimits(TorqueCurrentLimits.NONE.peakForward(), Amps.of(0.0)))
                  .withGearRatio(30.0 / 18.0)
                  .withEnableFOC(true)
                  .withFollower(new FollowerMotor(42, MotorAlignment.OPPOSED))
                  .withFollower(new FollowerMotor(43, MotorAlignment.ALIGNED))
                  .withFollower(new FollowerMotor(44, MotorAlignment.OPPOSED))
                  .build())
          .withVoltageGains(
              Gains.angularVelocity(Volts) // TODO: Use Real Value
                  .withPrefix("Shooter/Flywheel/Voltage")
                  .build())
          .withCurrentGains(
              Gains.angularVelocity(Amps) // TODO: Use Real Value
                  .withPrefix("Shooter/Flywheel/Torque")
                  .withKP(AmpsPerRotationPerSecond.ofNative(10))
                  .withKS(Amps.of(3.24994))
                  .withKV(AmpsPerRotationPerSecond.ofNative(0.113092))
                  .withKA(AmpsPerRotationPerSecondSquared.ofNative(1.82274))
                  .build())
          .withFlywheelGearbox(DCMotor.getKrakenX60Foc(4))
          // Measured by the torque characterization on 2026-12-29
          .withPlant(
              PlantCharacterization.current()
                  .withKS(Amps.of(3.24994))
                  .withKV(AmpsPerRotationPerSecond.ofNative(0.113092))
                  .withKA(AmpsPerRotationPerSecondSquared.ofNative(1.82274))
                  .withGravityType(GravityType.NONE)
                  .build())
          .withConstraints(
              AngularVelocityConstraints.builder()
                  .withPrefix("Shooter/Flywheel")
                  .withMaxVelocity(RadiansPerSecond.of(1000))
                  .withMaxAcceleration(RadiansPerSecondPerSecond.of(1000))
                  .withGoalTolerance(RadiansPerSecond.of(1))
                  .build())
          .withVelocityOffsetStep(RadiansPerSecond.of(5))
          .withVoltageOffsetStep(Volts.of(1))
          .withVoltageCharacterization(
              CharacterizationConfig.voltage()
                  .withPrefix("Shooter/Flywheel/Characterization/Voltage")
                  .withRampRate(VoltsPerSecond.ofNative(0.5))
                  .withStepOutput(Volts.of(8))
                  .withQuasistaticTimeout(Seconds.of(24))
                  .withDynamicTimeout(Seconds.of(10))
                  .withSettleTime(Seconds.of(1))
                  .build())
          .withCurrentCharacterization(
              CharacterizationConfig.current()
                  .withPrefix("Shooter/Flywheel/Characterization/Torque")
                  .withRampRate(AmpsPerSecond.ofNative(5))
                  .withStepOutput(Amps.of(40))
                  .withQuasistaticTimeout(Seconds.of(10))
                  .withDynamicTimeout(Seconds.of(10))
                  .withSettleTime(Seconds.of(1))
                  .build())
          .build();

  /** The fastest the flywheel can spin, at 12 V with no load. */
  public static final AngularVelocity FLYWHEEL_FREE_SPEED =
      RadiansPerSecond.of(
          SHOOT_CONSTANTS.flywheelGearbox.freeSpeed / SHOOT_CONSTANTS.motor.gearRatio);

  private static final Angle HOOD_MIN_ANGLE = Degrees.of(0.5);
  private static final double HOOD_GEAR_RATIO = (56.0 / 12.0) * (150.0 / 10.0);
  private static final DCMotor HOOD_GEARBOX = DCMotor.getKrakenX44Foc(1);
  private static final Angle HOOD_MAX_ANGLE = Degrees.of(35.0);

  public static final ArmConstants HOOD_CONSTANTS =
      ArmConstants.builder()
          .withMotor(
              MotorConfig.builder()
                  .withCanId(45)
                  .withBus(CANBusId.port(CANPort.CAN_S4))
                  .withDirection(MotorDirection.CLOCKWISE_POSITIVE)
                  .withCurrentLimits(new CurrentLimits(40, 30))
                  .withSoftLimits(SoftLimits.between(HOOD_MIN_ANGLE, HOOD_MAX_ANGLE))
                  .withGearRatio(HOOD_GEAR_RATIO)
                  .withSlot(
                      GainSlot.ZERO,
                      SlotConfig.position(
                          Gains.angularPosition(Volts)
                              .withPrefix("Shooter/Hood")
                              .withKP(VoltsPerRotation.ofNative(2000))
                              .withKS(Volts.of(0.413643))
                              .withKV(VoltsPerRotationPerSecond.ofNative(6.96421))
                              .withKA(VoltsPerRotationPerSecondSquared.ofNative(0.0979839))
                              .withKG(Volts.of(0.185068))
                              .build(),
                          GravityType.COSINE))
                  .build())
          .withArmParameters(
              ArmConstants.ArmParameters.builder()
                  .withArmGearbox(HOOD_GEARBOX)
                  .withMinAngle(HOOD_MIN_ANGLE)
                  .withMaxAngle(HOOD_MAX_ANGLE)
                  // Measured on 2026-12-29. kV is within 4% of the motor model's. kA is rough: it
                  // moved about 30% between runs, since the hood's travel keeps the legs short
                  .withPlant(
                      PlantCharacterization.voltage()
                          .withKS(Volts.of(0.413643))
                          .withKV(VoltsPerRotationPerSecond.ofNative(6.96421))
                          .withKA(VoltsPerRotationPerSecondSquared.ofNative(0.0979839))
                          .withKG(Volts.of(0.185068))
                          .withGravityType(GravityType.COSINE)
                          .build())
                  .build())
          .withConstraints(
              AngularPositionConstraints.builder()
                  .withPrefix("Shooter/Hood")
                  .withMaxVelocity(RadiansPerSecond.of(15))
                  .withMaxAcceleration(RadiansPerSecondPerSecond.of(30))
                  .withGoalTolerance(Degrees.of(1))
                  .build())
          .withCharacterization(
              CharacterizationConfig.voltage()
                  .withPrefix("Shooter/Hood/Characterization")
                  .withRampRate(VoltsPerSecond.ofNative(0.75))
                  .withStepOutput(Volts.of(4.5))
                  .withQuasistaticTimeout(Seconds.of(4))
                  .withDynamicTimeout(Seconds.of(4))
                  .withSettleTime(Seconds.of(1))
                  .build())
          .withPositionOffsetStep(Degrees.of(1))
          .withVoltageOffsetStep(Volts.of(0.5))
          .build();

  /** Drive back into the hard stop at 1 V until it holds 20 A for 0.15 s. */
  public static final CurrentHoming.Config<AngleUnit> HOOD_HOMING =
      new CurrentHoming.Config<>(
          CurrentHoming.Output.volts(Volts.of(-1.0)),
          Amps.of(20.0),
          Seconds.of(0.15),
          Degrees.of(0.0));

  /**
   * How long hood homing can run before it gives up, so a missed stop can't lock out the shooter.
   */
  public static final Time HOOD_HOMING_TIMEOUT = Seconds.of(3.0);

  public enum ShooterGoal {
    SCORE,
    FEED,
    FIXED_SHOTS,
    STOW,
    ZERO,
    STOP,
    IDLE
  }
}
