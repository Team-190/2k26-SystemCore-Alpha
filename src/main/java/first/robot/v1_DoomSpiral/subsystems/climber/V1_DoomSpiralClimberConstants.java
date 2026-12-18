package first.robot.v1_DoomSpiral.subsystems.climber;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Volts;

import edu.wpi.team190.gompeilib.io.motor.config.MotorDirection;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import first.robot.shared.subsystems.climber.ClimberConstants;
import first.robot.v1_DoomSpiral.V1_DoomSpiralConstants;

public class V1_DoomSpiralClimberConstants {
  public static final ArmConstants CLIMBER_CONSTANTS =
      ClimberConstants.climberConstants(
          60,
          V1_DoomSpiralConstants.MECHANISM_BUS,
          MotorDirection.COUNTER_CLOCKWISE_POSITIVE,
          Volts.of(5.0),
          Degrees.of(5.0));
}
