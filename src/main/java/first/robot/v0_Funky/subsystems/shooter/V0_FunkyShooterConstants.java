package first.robot.v0_Funky.subsystems.shooter;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.characterization.CharacterizationConfig;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.control.constraints.AngularVelocityConstraints;
import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorDirection;
import edu.wpi.team190.gompeilib.io.motor.config.NeutralMode;
import edu.wpi.team190.gompeilib.io.motor.config.SlotConfig;
import edu.wpi.team190.gompeilib.io.motor.config.SoftLimits;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import edu.wpi.team190.gompeilib.robot.mechanisms.flywheel.GenericFlywheelConstants;
import first.robot.shared.subsystems.turret.TurretConstants;
import first.robot.shared.subsystems.turret.TurretConstants.TurretAngleCalculation;
import first.robot.v0_Funky.V0_FunkyConstants;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;

public class V0_FunkyShooterConstants {
  private static final double FLYWHEEL_GEAR_RATIO = 1.0;
  private static final DCMotor FLYWHEEL_GEARBOX = DCMotor.getKrakenX60Foc(2);

  public static final GenericFlywheelConstants SHOOT_CONSTANTS =
      GenericFlywheelConstants.builder()
          .withMotor(
              MotorConfig.builder()
                  .withCanId(30)
                  .withBus(V0_FunkyConstants.MECHANISM_BUS)
                  .withDirection(MotorDirection.COUNTER_CLOCKWISE_POSITIVE)
                  .withNeutralMode(NeutralMode.COAST)
                  .withCurrentLimits(
                      CurrentLimits.builder()
                          .withSupplyCurrentLimit(Amps.of(40.0))
                          .withStatorCurrentLimit(Amps.of(80.0))
                          .build())
                  .withGearRatio(FLYWHEEL_GEAR_RATIO)
                  .withEnableFOC(false)
                  .build())
          .withVoltageGains(
              Gains.angularVelocity(Volts).withPrefix("Shooter/Flywheel/Voltage").build())
          .withCurrentGains(
              Gains.angularVelocity(Amps)
                  .withPrefix("Shooter/Flywheel/Torque")
                  .withKP(AmpsPerRotationPerSecond.ofNative(0.1))
                  .withKS(Amps.of(0.2))
                  .withKV(AmpsPerRotationPerSecond.ofNative(0.12))
                  .build())
          .withFlywheelGearbox(FLYWHEEL_GEARBOX)
          // The old robot's moment of inertia; the flywheel was never characterized
          .withPlant(
              PlantCharacterization.ofInertia(
                      FLYWHEEL_GEARBOX, FLYWHEEL_GEAR_RATIO, KilogramSquareMeters.of(0.05))
                  .build())
          .withConstraints(
              AngularVelocityConstraints.builder()
                  .withPrefix("Shooter/Flywheel")
                  .withMaxVelocity(RadiansPerSecond.of(4))
                  .withMaxAcceleration(RadiansPerSecondPerSecond.of(6))
                  .withGoalTolerance(RadiansPerSecond.of(5))
                  .build())
          .withVelocityOffsetStep(RadiansPerSecond.of(5))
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
                  .withStepOutput(Amps.of(30))
                  .withQuasistaticTimeout(Seconds.of(10))
                  .withDynamicTimeout(Seconds.of(10))
                  .withSettleTime(Seconds.of(10))
                  .build())
          .build();

  private static final double TURRET_GEAR_RATIO = 120.0 / 20;
  private static final DCMotor TURRET_GEARBOX = DCMotor.getKrakenX60Foc(1);
  private static final Angle TURRET_MIN_ANGLE = Radians.of(-2 * Math.PI);
  private static final Angle TURRET_MAX_ANGLE = Radians.of(2 * Math.PI);

  public static final TurretConstants TURRET_CONSTANTS =
      TurretConstants.builder()
          .withArm(
              ArmConstants.builder()
                  .withMotor(
                      MotorConfig.builder()
                          .withCanId(18)
                          .withBus(V0_FunkyConstants.MECHANISM_BUS)
                          // The old robot always ran the turret counter-clockwise positive
                          .withDirection(MotorDirection.COUNTER_CLOCKWISE_POSITIVE)
                          .withNeutralMode(NeutralMode.BRAKE)
                          .withCurrentLimits(
                              CurrentLimits.builder()
                                  .withSupplyCurrentLimit(Amps.of(30.0))
                                  .withStatorCurrentLimit(Amps.of(30.0))
                                  .build())
                          .withSoftLimits(SoftLimits.between(TURRET_MIN_ANGLE, TURRET_MAX_ANGLE))
                          .withGearRatio(TURRET_GEAR_RATIO)
                          .withEnableFOC(true)
                          // The gains the Talon ran, per turret rotation
                          .withSlot(
                              GainSlot.ZERO,
                              SlotConfig.position(
                                  Gains.angularPosition(Volts)
                                      .withPrefix("Turret")
                                      .withKP(VoltsPerRotation.ofNative(28.624920))
                                      .withKD(VoltsPerRotationPerSecond.ofNative(0.5))
                                      .withKS(Volts.of(0.158040))
                                      .withKV(VoltsPerRotationPerSecond.ofNative(0.11377))
                                      .withKA(VoltsPerRotationPerSecondSquared.ofNative(0.0031713))
                                      .build()))
                          .build())
                  .withArmParameters(
                      ArmConstants.ArmParameters.builder()
                          .withArmGearbox(TURRET_GEARBOX)
                          .withMinAngle(TURRET_MIN_ANGLE)
                          .withMaxAngle(TURRET_MAX_ANGLE)
                          // The characterized plant. Its kV matches the motor model per radian per
                          // second, so it was characterized in radians.
                          .withPlant(
                              PlantCharacterization.voltage()
                                  .withKS(Volts.of(0.158040))
                                  .withKV(VoltsPerRadianPerSecond.ofNative(0.11377))
                                  .withKA(VoltsPerRadianPerSecondSquared.ofNative(0.0031713))
                                  .build())
                          .build())
                  // The old robot gave Motion Magic these numbers in radians, which the Talon read
                  // as rotations, so these are what it ran
                  .withConstraints(
                      AngularPositionConstraints.builder()
                          .withPrefix("Turret")
                          .withMaxVelocity(RotationsPerSecond.of(89.566371))
                          .withMaxAcceleration(RotationsPerSecondPerSecond.of(35.566371))
                          .withGoalTolerance(Degrees.of(3))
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
          .withRobotToTurretTransform(new Transform3d())
          .withAimingFeedforwardGains(
              Gains.angularPosition(Volts)
                  .withPrefix("Turret/Aiming")
                  .withKS(Volts.of(0.5))
                  .withKV(VoltsPerRadianPerSecond.ofNative(0.1))
                  .withKA(VoltsPerRadianPerSecondSquared.ofNative(0.025))
                  .build())
          .withTurretAngleCalculation(
              TurretAngleCalculation.builder()
                  .withGear0ToothCount(120)
                  .withGear1ToothCount(17)
                  .withGear2ToothCount(16)
                  .build())
          .build();
}
