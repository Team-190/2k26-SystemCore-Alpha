package edu.wpi.team190.gompeilib.robot.mechanisms.flywheel;

import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.characterization.CharacterizationConfig;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.control.constraints.AngularVelocityConstraints;
import edu.wpi.team190.gompeilib.io.motor.MotorControllerGroup;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.config.MotionProfileConfig;
import edu.wpi.team190.gompeilib.io.motor.config.MotorConfig;
import edu.wpi.team190.gompeilib.io.motor.config.SlotConfig;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.io.motor.outputs.OutputType;
import edu.wpi.team190.gompeilib.io.physics.MechanismSim;
import edu.wpi.team190.gompeilib.io.physics.PlantMechanismSim;
import edu.wpi.team190.gompeilib.logging.Trace;
import edu.wpi.team190.gompeilib.robot.common.characterization.Characterizable;
import edu.wpi.team190.gompeilib.robot.common.characterization.ConstraintConfigurable;
import edu.wpi.team190.gompeilib.robot.common.core.MechanismConversion;
import edu.wpi.team190.gompeilib.robot.common.core.MechanismCore;
import edu.wpi.team190.gompeilib.robot.common.core.TuningBindings;
import edu.wpi.team190.gompeilib.robot.common.openloop.CurrentControllable;
import edu.wpi.team190.gompeilib.robot.common.openloop.DutyCycleControllable;
import edu.wpi.team190.gompeilib.robot.common.openloop.OpenLoopControl;
import edu.wpi.team190.gompeilib.robot.common.openloop.OpenLoopControls;
import edu.wpi.team190.gompeilib.robot.common.openloop.VoltageControllable;
import edu.wpi.team190.gompeilib.robot.common.position.MotionReadable;
import edu.wpi.team190.gompeilib.robot.common.velocity.VelocityControl;
import edu.wpi.team190.gompeilib.robot.common.velocity.VelocityControllable;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularAccelerationUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.CurrentUnit;
import org.wpilib.units.DimensionlessUnit;
import org.wpilib.units.VoltageUnit;

/**
 * A velocity-controlled flywheel: one leader motor and any number of followers. Voltage velocity
 * control uses its voltage gains in slot {@code ZERO}; torque-current velocity control uses its
 * current gains in slot {@code ONE}.
 */
public class GenericFlywheel
    implements VelocityControllable<AngularVelocityUnit>,
        VoltageControllable,
        CurrentControllable,
        DutyCycleControllable,
        MotionReadable<AngleUnit, AngularVelocityUnit>,
        ConstraintConfigurable<AngularVelocityConstraints>,
        Characterizable {
  /** The slot voltage velocity control uses. */
  public static final GainSlot VOLTAGE_SLOT = GainSlot.ZERO;

  /** The slot torque-current velocity control uses. */
  public static final GainSlot CURRENT_SLOT = GainSlot.ONE;

  private static final MechanismConversion<AngleUnit, AngularVelocityUnit, AngularAccelerationUnit>
      CONVERSION = MechanismConversion.angular();

  private final MechanismCore core;
  private final VelocityControl<AngularVelocityUnit> velocityControl;
  private final OpenLoopControls openLoop;

  private final CharacterizationConfig<VoltageUnit> voltageCharacterizationConfig;
  private final CharacterizationConfig<CurrentUnit> currentCharacterizationConfig;

  /**
   * Creates a flywheel. It starts idle.
   *
   * @param motorFactory how to build the flywheel's motors
   * @param subsystem the subsystem that owns the flywheel, for its log prefix
   * @param constants the flywheel's constants
   * @param name the flywheel's name; it logs under {@code <subsystem>/<name>}
   * @param velocityGoal the initial velocity goal
   * @param voltageGoal the initial voltage goal
   */
  public GenericFlywheel(
      MotorIOFactory motorFactory,
      Subsystem subsystem,
      GenericFlywheelConstants constants,
      String name,
      Setpoint<AngularVelocityUnit> velocityGoal,
      Setpoint<VoltageUnit> voltageGoal) {
    if (!constants.motor.slots.isEmpty()) {
      throw new IllegalArgumentException(
          name + "'s motor slots must be empty; set voltageGains and currentGains instead");
    }
    MotorConfig config =
        constants.motor.toBuilder()
            .withMotionProfile(profile(constants.constraints))
            .withSlot(VOLTAGE_SLOT, SlotConfig.velocity(constants.voltageGains))
            .withSlot(CURRENT_SLOT, SlotConfig.velocity(constants.currentGains))
            .build();
    MotorControllerGroup motors = new MotorControllerGroup(config, motorFactory);
    core = new MechanismCore(motors, subsystem, name);
    velocityControl =
        new VelocityControl<>(
            core,
            CONVERSION,
            velocityGoal,
            () -> constants.constraints.goalTolerance().get(),
            constants.motor.enableFOC);
    velocityControl.setGainSlot(VOLTAGE_SLOT);
    velocityControl.setGainSlot(OutputType.CURRENT, CURRENT_SLOT);
    openLoop =
        OpenLoopControls.create(
            core, config, voltageGoal, constants.currentOffsetStep, constants.dutyCycleOffsetStep);

    voltageCharacterizationConfig = constants.voltageCharacterization;
    currentCharacterizationConfig = constants.currentCharacterization;

    TuningBindings.bindGains(motors, config);
    TuningBindings.bindConstraints(motors, constants.constraints, GenericFlywheel::profile);
  }

  /**
   * Creates a flywheel with zero velocity and voltage goals, limited to what the motors can reach.
   *
   * @param motorFactory how to build the flywheel's motors
   * @param subsystem the subsystem that owns the flywheel, for its log prefix
   * @param constants the flywheel's constants
   * @param name the flywheel's name; it logs under {@code <subsystem>/<name>}
   */
  public GenericFlywheel(
      MotorIOFactory motorFactory,
      Subsystem subsystem,
      GenericFlywheelConstants constants,
      String name) {
    this(
        motorFactory,
        subsystem,
        constants,
        name,
        new Setpoint<>(
            RadiansPerSecond.of(0),
            constants.velocityOffsetStep,
            RadiansPerSecond.of(-constants.flywheelGearbox.freeSpeed / constants.motor.gearRatio),
            RadiansPerSecond.of(constants.flywheelGearbox.freeSpeed / constants.motor.gearRatio)),
        new Setpoint<>(Volts.of(0), constants.voltageOffsetStep, Volts.of(-12), Volts.of(12)));
  }

  /**
   * Creates a flywheel with a zero voltage goal.
   *
   * @param motorFactory how to build the flywheel's motors
   * @param subsystem the subsystem that owns the flywheel, for its log prefix
   * @param constants the flywheel's constants
   * @param name the flywheel's name; it logs under {@code <subsystem>/<name>}
   * @param velocityGoal the initial velocity goal
   */
  public GenericFlywheel(
      MotorIOFactory motorFactory,
      Subsystem subsystem,
      GenericFlywheelConstants constants,
      String name,
      Setpoint<AngularVelocityUnit> velocityGoal) {
    this(
        motorFactory,
        subsystem,
        constants,
        name,
        velocityGoal,
        new Setpoint<>(Volts.of(0), constants.voltageOffsetStep, Volts.of(-12), Volts.of(12)));
  }

  /**
   * Builds the physics model for simulating a flywheel.
   *
   * @param constants the flywheel's constants
   * @return the physics model
   */
  public static MechanismSim simMechanism(GenericFlywheelConstants constants) {
    return new PlantMechanismSim(
        constants.flywheelGearbox, constants.motor.gearRatio, constants.plant);
  }

  private static MotionProfileConfig profile(AngularVelocityConstraints constraints) {
    return CONVERSION.trapezoidal(
        constraints.maxVelocity().get(), constraints.maxAcceleration().get());
  }

  /**
   * Replaces the voltage velocity gains. The gains are not watched for edits.
   *
   * @param gains the gains
   */
  public void updateVoltageGains(
      Gains<VoltageUnit, AngularVelocityUnit, AngularVelocityUnit> gains) {
    core.getMotors().updateGains(SlotConfig.velocity(gains), VOLTAGE_SLOT);
  }

  /**
   * Replaces the torque-current velocity gains. The gains are not watched for edits.
   *
   * @param gains the gains
   */
  public void updateCurrentGains(
      Gains<CurrentUnit, AngularVelocityUnit, AngularVelocityUnit> gains) {
    core.getMotors().updateGains(SlotConfig.velocity(gains), CURRENT_SLOT);
  }

  /**
   * Replaces a slot's gains, checking that the voltage and torque-current slots get gains in their
   * own output type.
   *
   * @param gains the slot's gains
   * @param slot the slot
   * @throws IllegalArgumentException if the gains' output doesn't match the slot's requests
   */
  @Override
  public void updateGains(SlotConfig gains, GainSlot slot) {
    if (slot == VOLTAGE_SLOT) {
      SlotConfig.requireOutputType(gains, OutputType.VOLTAGE, core.getTopic() + " voltage slot");
    } else if (slot == CURRENT_SLOT) {
      SlotConfig.requireOutputType(gains, OutputType.CURRENT, core.getTopic() + " current slot");
    }
    core.getMotors().updateGains(gains, slot);
  }

  @Override
  public MechanismCore core() {
    return core;
  }

  @Override
  public VelocityControl<AngularVelocityUnit> velocityControl() {
    return velocityControl;
  }

  @Override
  public OpenLoopControl<VoltageUnit> voltageControl() {
    return openLoop.voltage();
  }

  @Override
  public OpenLoopControl<CurrentUnit> currentControl() {
    return openLoop.current();
  }

  @Override
  public OpenLoopControl<DimensionlessUnit> dutyCycleControl() {
    return openLoop.dutyCycle();
  }

  @Override
  public MechanismConversion<AngleUnit, AngularVelocityUnit, AngularAccelerationUnit> conversion() {
    return CONVERSION;
  }

  @Override
  public MotionProfileConfig motionProfile(AngularVelocityConstraints constraints) {
    return profile(constraints);
  }

  @Override
  @Trace
  public void periodic() {
    core.periodic();
  }

  /**
   * Returns a command that characterizes the flywheel in voltage and prints its plant and gains.
   *
   * @return the command
   */
  public Command characterizeVoltage() {
    return characterize(voltageCharacterizationConfig, openLoop.voltage()::request);
  }

  /**
   * Returns a command that characterizes the flywheel in torque current and prints its plant and
   * gains.
   *
   * @return the command
   */
  public Command characterizeTorque() {
    return characterize(currentCharacterizationConfig, openLoop.current()::request);
  }
}
