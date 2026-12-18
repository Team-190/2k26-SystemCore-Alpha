package first.robot.v0_Funky.subsystems.feeder;

import static org.wpilib.units.Units.Volts;

import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRoller;
import org.wpilib.command2.SubsystemBase;

public class Feeder extends SubsystemBase {
  private final GenericRoller roller;

  public Feeder(MotorIOFactory motorFactory) {
    setName("Feeder");
    roller = new GenericRoller(motorFactory, this, FeederConstants.FEEDER_CONSTANTS, "Roller");
  }

  @Override
  public void periodic() {
    roller.periodic();
  }

  public void setVoltage(double voltage) {
    roller.setVoltageGoal(Volts.of(voltage));
  }
}
