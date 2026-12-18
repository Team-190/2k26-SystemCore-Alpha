package first.robot.shared.subsystems.climber;

import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Volts;

import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.io.physics.MechanismSim;
import edu.wpi.team190.gompeilib.io.physics.PlantMechanismSim;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.Arm;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import first.robot.shared.subsystems.climber.ClimberConstants.ClimberGoal;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.units.measure.Angle;

/** The climber shared by DoomSpiral and Turnover, on a GompeiLib {@link Arm}. */
public class Climber extends SubsystemBase {
  private final Arm arm;
  private final ArmConstants constants;

  private Angle goal;

  private ClimberGoal state;

  @AutoLogOutput(key = "Climber/isClimbed")
  private boolean isClimbed; // TODO: Update this

  /**
   * Creates a climber.
   *
   * @param motorFactory how to build the climber's motor
   * @param constants the climber's constants, from {@link ClimberConstants#climberConstants}
   */
  /**
   * The climber's physics sim. Unlike {@link Arm#simMechanism}, which starts the arm at its minimum
   * angle, it starts the climber at zero, where the climber seeds its encoder, so the sim and the
   * encoder agree from the first loop.
   *
   * @param constants the climber's constants
   * @return the climber's physics sim
   */
  public static MechanismSim simMechanism(ArmConstants constants) {
    ArmConstants.ArmParameters parameters = constants.armParameters;
    return new PlantMechanismSim(
        parameters.armGearbox(),
        constants.motor.gearRatio,
        parameters.plant(),
        parameters.minAngle(),
        parameters.maxAngle(),
        Radians.zero());
  }

  public Climber(MotorIOFactory motorFactory, ArmConstants constants) {
    setName("Climber");
    this.constants = constants;
    arm = new Arm(motorFactory, this, "Arm", constants);

    goal = Radians.zero();

    state = ClimberGoal.DEFAULT;
    arm.setPosition(Radians.zero());
  }

  @Override
  public void periodic() {
    arm.periodic();

    Logger.recordOutputMeasure(getName() + "/Goal", goal);
    Logger.recordOutput(getName() + "/At Goal Real", atGoal());
    Logger.recordOutput(getName() + "/State", state);
  }

  /** The climber's angle, over more than one turn. */
  public Angle getArmPosition() {
    return Radians.of(arm.getPosition().in(Radians));
  }

  /**
   * Sets the voltage being passed into the arm subsystem.
   *
   * @param voltage the voltage passed into the arm.
   * @return A command that sets the specified voltage.
   */
  public Command setVoltage(double voltage) {
    return Commands.runOnce(() -> arm.setVoltageGoal(Volts.of(voltage)));
  }

  /**
   * Resets position of the arm subsystem to the given position.
   *
   * @param position the position to reset the arm to.
   * @return a command that resets the arm to the given position.
   */
  public Command setPosition(Angle position) {
    return Commands.runOnce(() -> arm.setPosition(position));
  }

  /**
   * Sets the goal for the arm subsystem to the given position.
   *
   * @param positionGoal the angle to set the arm to.
   * @param gainSlot the gain slot to hold it with
   * @return A command that sets the arm to the given position, waits until the arm is at the goal,
   *     and then stops it.
   */
  public Command setPositionGoal(Angle positionGoal, GainSlot gainSlot) {
    return this.runOnce(
            () -> {
              goal = positionGoal;
              arm.setPositionGainSlot(gainSlot);
            })
        .andThen(
            Commands.runOnce(() -> arm.setPositionGoal(positionGoal)),
            arm.waitUntilAtPositionGoal())
        .andThen(stop());
  }

  /**
   * Sets the goal for the arm subsystem to the given position.
   *
   * @param climberGoal the ClimberGoal to set the arm to.
   * @return A command that sets the arm to the given position and waits until the arm is at the
   *     goal.
   */
  public Command setPositionGoal(ClimberGoal climberGoal) {
    return setPositionGoal(climberGoal.getPosition(), GainSlot.ONE);
  }

  public Command waitUntilPosition() {
    return Commands.waitUntil(this::atGoal);
  }

  public boolean atGoal() {
    return Math.abs(getArmPosition().in(Radians) - goal.in(Radians))
        < constants.constraints.getGoalTolerance(Radians);
  }

  public Command stop() {
    return setVoltage(0);
  }

  /**
   * Climbs from level 1, flipping onto level 2.
   *
   * @return a command that drives the climber to the level 2 flip goal and then stops it.
   */
  public Command climbSequenceL3() {
    return setPositionGoal(ClimberGoal.L2_FLIP_GOAL);
  }

  /**
   * A command that sets the arm to the auto position for level 1, and then waits until the arm is
   * at the goal.
   *
   * @return A command that sets the arm to the auto position for level 1, and then waits until the
   *     arm is at the goal.
   */
  public Command climbAutoSequence() {
    return Commands.sequence(
        Commands.runOnce(() -> state = ClimberGoal.L1_AUTO_POSITION_GOAL), waitUntilPosition());
  }

  public Command runZeroSequence() { // add actual zeroing later
    return Commands.sequence(
        setPosition(Radians.zero()), setPositionGoal(Radians.zero(), GainSlot.ZERO));
  }

  public Command resetClimberZero() {
    return Commands.sequence(setPosition(Radians.zero()));
  }

  public Command clockwiseSlow() {
    return setVoltage(-ClimberConstants.SLOW_VOLTAGE);
  }

  public Command counterClockwiseSlow() {
    return setVoltage(ClimberConstants.SLOW_VOLTAGE);
  }

  public Command setPositionDefault() {
    return setPositionGoal(ClimberGoal.DEFAULT.getPosition(), GainSlot.ZERO);
  }

  public Command setPositionL1() {
    return setPositionGoal(ClimberGoal.L1_POSITION_GOAL.getPosition(), GainSlot.ZERO);
  }

  /** Characterizes the climber and prints its plant and gains. */
  public Command characterize() {
    Command characterize = arm.characterize();
    characterize.addRequirements(this);
    return characterize;
  }
}
