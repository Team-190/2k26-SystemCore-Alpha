package first.robot.v1_DoomSpiral.subsystems.spindexer;

import static first.robot.v1_DoomSpiral.subsystems.spindexer.V1_DoomSpiralSpindexerState.*;
import static org.wpilib.units.Units.Volts;

import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.logging.Trace;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRoller;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Angle;

public class V1_DoomSpiralSpindexer extends SubsystemBase {
  private V1_DoomSpiralSpindexerState state;
  private final Setpoint<VoltageUnit> voltageGoal;

  private final GenericRoller spindexer;
  private final GenericRoller kicker;
  private final GenericRoller feeder;

  /**
   * Constructor for the DoomSpiral Spindexer subsystem.
   *
   * @param spindexerMotors how to build the spindexer's motor
   * @param kickerMotors how to build the kicker's motor
   * @param feederMotors how to build the feeder's motor
   */
  public V1_DoomSpiralSpindexer(
      MotorIOFactory spindexerMotors,
      MotorIOFactory kickerMotors,
      MotorIOFactory feederMotors,
      String kickerName,
      String feederName) {
    setName("Spindexer");
    spindexer =
        new GenericRoller(
            spindexerMotors,
            this,
            V1_DoomSpiralSpindexerConstants.SPINDEXER_CONSTANTS,
            "Spindexer");
    kicker =
        new GenericRoller(
            kickerMotors,
            this,
            V1_DoomSpiralSpindexerConstants.KICKER_ROLLER_CONSTANTS,
            kickerName);
    feeder =
        new GenericRoller(
            feederMotors,
            this,
            V1_DoomSpiralSpindexerConstants.FEEDER_ROLLER_CONSTANTS,
            feederName);

    state = STOP;
    voltageGoal =
        new Setpoint<>(
            Volts.zero(),
            V1_DoomSpiralSpindexerConstants.SPINDEXER_INCREMENT_VOLTAGE,
            Volts.of(-12),
            Volts.of(12));
  }

  /** Periodic method for the Spindexer subsystem. Updates inputs periodically. */
  @Override
  @Trace
  public void periodic() {
    Logger.recordOutputMeasure(getName() + "/Voltage Goal", voltageGoal.getSetpoint());
    Logger.recordOutput(
        "Spindexer/RollerFeeder/Voltage Magnitude",
        Math.abs(feeder.getVoltageGoal().getSetpoint().baseUnitMagnitude()));
    Logger.recordOutput(
        "Spindexer/RollerFeeder/Voltage Offset",
        feeder.getVoltageGoal().getOffset().baseUnitMagnitude());
    Logger.recordOutput(
        getName() + "/Voltage Goal Magnitude",
        String.format("%.1f", Math.abs(voltageGoal.getSetpoint().baseUnitMagnitude())));
    Logger.recordOutput(
        getName() + "/Voltage Offset",
        String.format("%.1f", voltageGoal.getOffset().baseUnitMagnitude()));

    spindexer.setVoltageGoal(
        switch (state) {
          case STOP -> Volts.zero();
          case OPEN_LOOP_VOLTAGE, SPINDEXER_ONLY_VOLTAGE ->
              Volts.of(voltageGoal.getNewSetpoint().in(Volts));
        });

    spindexer.periodic();
    kicker.periodic();
    feeder.periodic();
  }

  /**
   * Gets the position of the spindexer subsystem.
   *
   * @return The position of the spindexer subsystem.
   */
  public Angle getSpindexerPosition() {
    return spindexer.motors().leader().feedback.position;
  }

  /**
   * Sets the voltage being passed into the spindexer, feeder, and kicker subsystems.
   *
   * @param spindexerVolts the voltage passed into the spindexer subsystem.
   * @param feederVolts the voltage passed into the feeder subsystem.
   * @param kickerVolts the voltage passed into the kicker subsystem.
   * @return A command that sets the specified voltage.
   */
  public Command setVoltage(double spindexerVolts, double feederVolts, double kickerVolts) {
    return Commands.runOnce(
        () -> {
          state = OPEN_LOOP_VOLTAGE;
          voltageGoal.setSetpoint(Volts.of(spindexerVolts));
          kicker.setVoltageGoal(Volts.of(kickerVolts));
          feeder.setVoltageGoal(Volts.of(feederVolts));
        });
  }

  /**
   * Sets the voltage being passed into the spindexer, feeder, and kicker subsystems.
   *
   * @param allVolts the voltage passed into the spindexer, feeder, and kicker.
   * @return A command that sets the specified voltage.
   */
  public Command setVoltage(double allVolts) {
    return setVoltage(allVolts, allVolts, allVolts);
  }

  /**
   * Sets the voltage being passed into the spindexer subsystem only.
   *
   * @param volts the voltage passed into the spindexer.
   * @return A command that sets the specified voltage.
   */
  public Command setSpindexerOnlyVoltage(double volts) {
    return Commands.runOnce(
        () -> {
          state = SPINDEXER_ONLY_VOLTAGE;
          voltageGoal.setSetpoint(Volts.of(volts));
          kicker.setVoltageGoal(Volts.zero());
          feeder.setVoltageGoal(Volts.zero());
        });
  }

  public Command stopSpindexer() {
    return Commands.runOnce(
        () -> {
          state = STOP;
          kicker.setVoltageGoal(Volts.zero());
          feeder.setVoltageGoal(Volts.zero());
        });
  }

  public Command increaseSpindexerVoltage() {
    return Commands.runOnce(voltageGoal::increment);
  }

  public Command decreaseSpindexerVoltage() {
    return Commands.runOnce(voltageGoal::decrement);
  }

  public Command increaseFeederVoltage() {
    return Commands.runOnce(() -> feeder.getVoltageGoal().increment());
  }

  public Command decreaseFeederVoltage() {
    return Commands.runOnce(() -> feeder.getVoltageGoal().decrement());
  }

  public Command agitateSpindexer() {
    return Commands.sequence(
            setSpindexerOnlyVoltage(V1_DoomSpiralSpindexerConstants.SPINDEXER_AGITATION_VOLTAGE),
            Commands.waitSeconds(0.25),
            setSpindexerOnlyVoltage(-V1_DoomSpiralSpindexerConstants.SPINDEXER_AGITATION_VOLTAGE),
            Commands.waitSeconds(0.25))
        .repeatedly();
  }
}
