package first.robot.shared.subsystems.climber;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.characterization.CharacterizationConfig;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.io.base.CANBusId;
import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.config.GravityType;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorDirection;
import edu.wpi.team190.gompeilib.io.motor.config.NeutralMode;
import edu.wpi.team190.gompeilib.io.motor.config.SlotConfig;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants.ArmParameters;
import lombok.AllArgsConstructor;
import lombok.Getter;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;

/**
 * The climber shared by DoomSpiral and Turnover: one Kraken X60 through 224:1. Each robot builds
 * its constants with {@link #climberConstants}, giving its CAN ID and direction.
 */
public class ClimberConstants {
  public static final double SLOW_VOLTAGE = 1.0;

  public static final double GEAR_RATIO = 224.0;
  public static final DCMotor GEARBOX = DCMotor.getKrakenX60Foc(1);

  /** The climber turns many times, so its travel is far wider than it ever goes. */
  public static final Angle MIN_ANGLE = Rotations.of(-50);

  public static final Angle MAX_ANGLE = Rotations.of(50);

  /**
   * Builds a robot's climber constants.
   *
   * @param canId the climber motor's CAN ID
   * @param bus the bus the motor is on
   * @param direction the motor's positive direction
   * @param voltageOffsetStep how far one voltage offset step moves the voltage goal
   * @param positionOffsetStep how far one position offset step moves the position goal
   * @return the climber's constants
   */
  public static ArmConstants climberConstants(
      int canId,
      CANBusId bus,
      MotorDirection direction,
      Voltage voltageOffsetStep,
      Angle positionOffsetStep) {
    return ArmConstants.builder()
        .withMotor(
            MotorConfig.builder()
                .withCanId(canId)
                .withBus(bus)
                .withDirection(direction)
                .withNeutralMode(NeutralMode.BRAKE)
                .withCurrentLimits(
                    CurrentLimits.builder()
                        .withSupplyCurrentLimit(Amps.of(40.0))
                        .withStatorCurrentLimit(Amps.of(80.0))
                        .build())
                .withGearRatio(GEAR_RATIO)
                .withEnableFOC(false)
                .withSlot(
                    GainSlot.ZERO,
                    SlotConfig.position(
                        Gains.angularPosition(Volts)
                            .withPrefix("Climber/Slot0")
                            .withKP(VoltsPerRotation.ofNative(25.0))
                            .withKS(Volts.of(0.061752))
                            .withKG(Volts.of(0.034689))
                            .withKV(VoltsPerRotationPerSecond.ofNative(26.487))
                            .withKA(VoltsPerRotationPerSecondSquared.ofNative(0.36032))
                            .build(),
                        GravityType.COSINE))
                .withSlot(
                    GainSlot.ONE,
                    SlotConfig.position(
                        Gains.angularPosition(Volts)
                            .withPrefix("Climber/Slot1")
                            .withKP(VoltsPerRotation.ofNative(450.0))
                            .withKS(Volts.of(0.1))
                            .withKG(Volts.of(0.034689))
                            .withKV(VoltsPerRotationPerSecond.ofNative(26.487))
                            .withKA(VoltsPerRotationPerSecondSquared.ofNative(0.36032))
                            .build(),
                        GravityType.COSINE))
                .build())
        .withArmParameters(
            ArmParameters.builder()
                .withArmGearbox(GEARBOX)
                .withMinAngle(MIN_ANGLE)
                .withMaxAngle(MAX_ANGLE)
                // The characterized plant
                .withPlant(
                    PlantCharacterization.voltage()
                        .withKS(Volts.of(0.061752))
                        .withKV(VoltsPerRotationPerSecond.ofNative(26.487))
                        .withKA(VoltsPerRotationPerSecondSquared.ofNative(0.36032))
                        .withKG(Volts.of(0.034689))
                        .withGravityType(GravityType.COSINE)
                        .build())
                .build())
        .withConstraints(
            AngularPositionConstraints.builder()
                .withPrefix("Climber")
                .withMaxVelocity(RadiansPerSecond.of(18))
                .withMaxAcceleration(RadiansPerSecondPerSecond.of(100))
                .withGoalTolerance(Radians.of(0.01))
                .build())
        .withCharacterization(
            CharacterizationConfig.voltage()
                .withPrefix("Climber/Characterization")
                .withRampRate(VoltsPerSecond.ofNative(1))
                .withStepOutput(Volts.of(4))
                .withQuasistaticTimeout(Seconds.of(5))
                .withDynamicTimeout(Seconds.of(3))
                .withSettleTime(Seconds.of(1))
                .build())
        .withVoltageOffsetStep(voltageOffsetStep)
        .withPositionOffsetStep(positionOffsetStep)
        .build();
  }

  /**
   * The climber's goals. They're {@link Angle}s, not {@code Rotation2d}s, since some are past a
   * full turn.
   */
  @AllArgsConstructor
  public enum ClimberGoal {
    L1_POSITION_GOAL(Degrees.of(115.927734)),
    L1_AUTO_POSITION_GOAL(Degrees.of(100.898438)),
    L1_AUTO_POSITION_GOAL_CLIMBED(Degrees.of(38.144531)),
    UNCLIMB(Degrees.of(200.748047)),
    L2_POSITION_GOAL(Degrees.of(270)),
    L2_FLIP_GOAL(Degrees.of(455.009766)),
    DEFAULT(Degrees.of(0));

    @Getter private final Angle position;
  }
}
