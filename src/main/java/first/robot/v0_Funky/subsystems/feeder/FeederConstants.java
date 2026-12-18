package first.robot.v0_Funky.subsystems.feeder;

import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.io.motor.config.CurrentLimits;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorDirection;
import edu.wpi.team190.gompeilib.io.motor.config.NeutralMode;
import edu.wpi.team190.gompeilib.io.physics.PlantCharacterization;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRollerConstants;
import first.robot.v0_Funky.V0_FunkyConstants;
import org.wpilib.math.system.DCMotor;

public class FeederConstants {
  private static final double GEAR_RATIO = 1.0 / 2.0;
  private static final DCMotor GEARBOX = DCMotor.getKrakenX60Foc(1);

  public static final GenericRollerConstants FEEDER_CONSTANTS =
      GenericRollerConstants.builder()
          .withMotor(
              MotorConfig.builder()
                  .withCanId(20)
                  .withBus(V0_FunkyConstants.MECHANISM_BUS)
                  .withDirection(MotorDirection.COUNTER_CLOCKWISE_POSITIVE)
                  .withNeutralMode(NeutralMode.BRAKE)
                  .withCurrentLimits(
                      CurrentLimits.builder()
                          .withSupplyCurrentLimit(Amps.of(20.0))
                          .withStatorCurrentLimit(Amps.of(20.0))
                          .build())
                  .withGearRatio(GEAR_RATIO)
                  .withEnableFOC(false)
                  .build())
          .withRollerGearbox(GEARBOX)
          .withPlant(
              PlantCharacterization.ofInertia(GEARBOX, GEAR_RATIO, KilogramSquareMeters.of(0.004))
                  .build())
          .withVoltageOffsetStep(Volts.of(1))
          .build();
}
