package first.robot.v1_DoomSpiral.subsystems.swank;

import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorDirection;
import edu.wpi.team190.gompeilib.io.motor.config.NeutralMode;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRollerConstants;
import first.robot.v1_DoomSpiral.V1_DoomSpiralConstants;
import org.wpilib.math.system.DCMotor;

public class V1_DoomSpiralSwankConstants {
  private static final double GEAR_RATIO = 52.0 / 12.0 * 24.0 / 18.0 * 15.0 / 14.0;
  private static final DCMotor GEARBOX = DCMotor.getKrakenX44Foc(1);

  public static final GenericRollerConstants SWANK_CONSTANTS =
      GenericRollerConstants.builder()
          .withMotor(
              MotorConfig.builder()
                  .withCanId(9)
                  .withBus(V1_DoomSpiralConstants.MECHANISM_BUS)
                  .withDirection(MotorDirection.COUNTER_CLOCKWISE_POSITIVE)
                  .withNeutralMode(NeutralMode.COAST)
                  .withCurrentLimits(
                      CurrentLimits.builder()
                          .withSupplyCurrentLimit(Amps.of(40.0))
                          .withStatorCurrentLimit(Amps.of(40.0))
                          .build())
                  .withGearRatio(GEAR_RATIO)
                  .build())
          .withRollerGearbox(GEARBOX)
          // The old robot's moment of inertia
          .withPlant(
              PlantCharacterization.ofInertia(GEARBOX, GEAR_RATIO, KilogramSquareMeters.of(0.004))
                  .build())
          .withVoltageOffsetStep(Volts.of(1))
          .build();

  public static final double SWANK_VOLTAGE = 12.0;
}
