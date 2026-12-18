package first.robot.v1_DoomSpiral.subsystems.spindexer;

import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorDirection;
import edu.wpi.team190.gompeilib.io.motor.config.NeutralMode;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRollerConstants;
import first.robot.v1_DoomSpiral.V1_DoomSpiralConstants;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Voltage;

public class V1_DoomSpiralSpindexerConstants {
  public static final double SPINDEXER_VOLTAGE = 12.0;
  public static final double SPINDEXER_SLOW_VOLTAGE = 2.0;
  public static final Voltage SPINDEXER_INCREMENT_VOLTAGE = Volts.of(0.25);

  public static final double SPINDEXER_AGITATION_VOLTAGE = 4.0;

  public static final GenericRollerConstants SPINDEXER_CONSTANTS =
      roller(
          40,
          MotorDirection.CLOCKWISE_POSITIVE,
          NeutralMode.COAST,
          40.0,
          DCMotor.getKrakenX60Foc(1),
          (117.0 / 10.0) * 2.5,
          0.0271553222);

  public static final GenericRollerConstants KICKER_ROLLER_CONSTANTS =
      roller(
          41,
          MotorDirection.CLOCKWISE_POSITIVE,
          NeutralMode.COAST,
          30.0,
          DCMotor.getKrakenX44(1),
          24.0 / 16.0,
          0.0000559571);

  public static final GenericRollerConstants FEEDER_ROLLER_CONSTANTS =
      roller(
          42,
          MotorDirection.CLOCKWISE_POSITIVE,
          NeutralMode.BRAKE,
          30.0,
          DCMotor.getKrakenX60Foc(1),
          1.0,
          0.0001710116);

  /** The spindexer's rollers differ only in these. Their plants are the old robot's inertias. */
  private static GenericRollerConstants roller(
      int canId,
      MotorDirection direction,
      NeutralMode neutralMode,
      double currentLimitAmps,
      DCMotor gearbox,
      double gearRatio,
      double momentOfInertia) {
    return GenericRollerConstants.builder()
        .withMotor(
            MotorConfig.builder()
                .withCanId(canId)
                .withBus(V1_DoomSpiralConstants.MECHANISM_BUS)
                .withDirection(direction)
                .withNeutralMode(neutralMode)
                .withCurrentLimits(
                    CurrentLimits.builder()
                        .withSupplyCurrentLimit(Amps.of(currentLimitAmps))
                        .withStatorCurrentLimit(Amps.of(currentLimitAmps))
                        .build())
                .withGearRatio(gearRatio)
                .withEnableFOC(false)
                .build())
        .withRollerGearbox(gearbox)
        .withPlant(
            PlantCharacterization.ofInertia(
                    gearbox, gearRatio, KilogramSquareMeters.of(momentOfInertia))
                .build())
        .withVoltageOffsetStep(SPINDEXER_INCREMENT_VOLTAGE)
        .build();
  }
}
