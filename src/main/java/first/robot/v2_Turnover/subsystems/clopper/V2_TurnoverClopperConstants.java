package first.robot.v2_Turnover.subsystems.clopper;

import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorDirection;
import edu.wpi.team190.gompeilib.io.motor.config.NeutralMode;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRollerConstants;
import first.robot.v2_Turnover.V2_TurnoverConstants;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Voltage;

public class V2_TurnoverClopperConstants {
  public static final Voltage ROLLER_FLOOR_FEED_VOLTAGE = Volts.of(9.0);
  public static final Voltage BALL_TUNNEL_FEED_VOLTAGE = Volts.of(11.0);
  public static final Voltage ROLLER_FLOOR_FEED_VOLTAGE_SLOW = Volts.of(4.0);
  public static final Voltage BALLS_TO_THE_WALL_FORWARD_VOLTAGE = Volts.of(11.0);
  public static final Voltage BALLS_TO_THE_WALL_REVERSE_VOLTAGE = Volts.of(-12.0);

  public static final double BALLS_TO_WALL_CURRENT_THRESHOLD = 50.0;

  public static final GenericRollerConstants ROLLER_FLOOR_CONSTANTS =
      roller(32, MotorDirection.CLOCKWISE_POSITIVE, 40.0, 30.0, 42.0 * 1.5);
  public static final GenericRollerConstants BALL_TUNNEL_BOTTOM_CONSTANTS =
      roller(31, MotorDirection.COUNTER_CLOCKWISE_POSITIVE, 40.0, 80.0, 42.0);
  public static final GenericRollerConstants BALL_TUNNEL_TOP_CONSTANTS =
      roller(30, MotorDirection.COUNTER_CLOCKWISE_POSITIVE, 40.0, 80.0, 42.0);
  public static final GenericRollerConstants BALLS_TO_THE_WALL_CONSTANTS =
      roller(33, MotorDirection.CLOCKWISE_POSITIVE, 30.0, 30.0, 2 * 120.0 / 24.0);

  /**
   * A coast-mode Kraken X60 roller with a 1 V offset step, simulated with the old robot's moment of
   * inertia.
   */
  private static GenericRollerConstants roller(
      int canId,
      MotorDirection direction,
      double supplyCurrentLimit,
      double statorCurrentLimit,
      double gearRatio) {
    DCMotor gearbox = DCMotor.getKrakenX60(1);
    return GenericRollerConstants.builder()
        .withMotor(
            MotorConfig.builder()
                .withCanId(canId)
                .withBus(V2_TurnoverConstants.MECHANISM_BUS)
                .withDirection(direction)
                .withNeutralMode(NeutralMode.COAST)
                .withCurrentLimits(new CurrentLimits(supplyCurrentLimit, statorCurrentLimit))
                .withGearRatio(gearRatio)
                .build())
        .withRollerGearbox(gearbox)
        .withPlant(
            PlantCharacterization.ofInertia(gearbox, gearRatio, KilogramSquareMeters.of(0.0001))
                .build())
        .withVoltageOffsetStep(Volts.of(1))
        .build();
  }
}
