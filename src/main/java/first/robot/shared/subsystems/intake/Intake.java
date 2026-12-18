package first.robot.shared.subsystems.intake;

import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.GompeiLib;
import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.io.encoder.interfaces.AbsoluteEncoderIO;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.logging.Trace;
import edu.wpi.team190.gompeilib.robot.mechanisms.linkage.FourBarLinkage;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRoller;
import first.robot.shared.subsystems.intake.IntakeConstants.IntakeState;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.units.VoltageUnit;
import org.wpilib.util.function.BooleanConsumer;

/**
 * A roller on a four-bar linkage, shared by DoomSpiral and Turnover. Each robot passes in its own
 * {@link IntakeConstants}.
 */
public class Intake extends SubsystemBase {
  private final IntakeConstants constants;
  private final GenericRoller roller;
  @Getter private final FourBarLinkage linkage;

  @Getter private IntakeState intakeState;
  private boolean overrideRoller;

  private final Setpoint<VoltageUnit> overrideVoltageSetpoint;
  private final Setpoint<VoltageUnit> normalVoltageSetpoint;

  private final BooleanSupplier fastIntakeRollers;

  private final IntakeStateSetter intakeStateSetter;

  public record IntakeStateSetter(
      BooleanConsumer stowed,
      BooleanConsumer collecting,
      BooleanConsumer spitting,
      BooleanConsumer slowCollecting) {
    public IntakeStateSetter() {
      this(b -> {}, b -> {}, b -> {}, b -> {});
    }
  }

  @Getter private boolean intakeAtStow;

  /**
   * Creates an intake.
   *
   * @param rollerMotors how to build the roller's motors
   * @param linkageMotors how to build the linkage's motors
   * @param linkageEncoder the linkage's absolute encoder, logged every loop, if it has one
   * @param constants the intake's constants
   * @param fastIntakeRollers whether to collect fast
   * @param intakeStateSetter what to tell about the intake's state
   */
  public Intake(
      MotorIOFactory rollerMotors,
      MotorIOFactory linkageMotors,
      Optional<AbsoluteEncoderIO> linkageEncoder,
      IntakeConstants constants,
      BooleanSupplier fastIntakeRollers,
      IntakeStateSetter intakeStateSetter) {
    setName("Intake");
    this.constants = constants;

    intakeState = IntakeState.STOW;

    overrideVoltageSetpoint =
        new Setpoint<>(
            Volts.of(0), constants.rollerConstants.voltageOffsetStep, Volts.of(-12), Volts.of(12));
    normalVoltageSetpoint =
        new Setpoint<>(
            Volts.of(0), constants.rollerConstants.voltageOffsetStep, Volts.of(-12), Volts.of(12));
    roller =
        new GenericRoller(
            rollerMotors, this, constants.rollerConstants, "Roller", normalVoltageSetpoint);
    linkage =
        new FourBarLinkage(
            linkageMotors,
            linkageEncoder,
            constants.linkageConstants,
            this,
            "",
            constants.intakeStates.get(IntakeState.STOW));

    intakeState = IntakeState.STOW;

    this.fastIntakeRollers = fastIntakeRollers;

    this.intakeStateSetter = intakeStateSetter;

    // setDefaultCommand(defaultCommand());
  }

  @Trace
  @Override
  public void periodic() {
    roller.periodic();
    linkage.periodic();

    if (overrideRoller) roller.setVoltageGoal(normalVoltageSetpoint);
    else {
      switch (intakeState) {
        case STOW:
          roller.setVoltageGoal(normalVoltageSetpoint);
          if (!linkage.atPositionGoal()) roller.setVoltageGoal(Volts.of(constants.extakeVoltage));
          else roller.setVoltageGoal(Volts.of(0.0));
          break;
        case INTAKE:
          if (fastIntakeRollers.getAsBoolean()) {
            roller.setVoltageGoal(normalVoltageSetpoint);
            roller.setVoltageGoal(Volts.of(constants.intakeVoltage));
          } else {
            roller.setVoltageGoal(overrideVoltageSetpoint);
            roller.setVoltageGoal(Volts.of(constants.slowIntakeVoltage));
          }
          break;
        case AGITATE:
          roller.setVoltageGoal(normalVoltageSetpoint);
          roller.setVoltageGoal(Volts.of(constants.agitateVoltage));
          break;
        default:
          break;
      }
    }

    Logger.recordOutput("Intake/Intake State", intakeState);

    if (intakeState.equals(IntakeState.INTAKE)) {
      intakeStateSetter
          .collecting()
          .accept(roller.getVoltageGoal().getSetpoint().in(Volts) == constants.intakeVoltage);
      intakeStateSetter
          .slowCollecting()
          .accept(roller.getVoltageGoal().getSetpoint().in(Volts) == constants.slowIntakeVoltage);
      intakeStateSetter.stowed().accept(false);
    } else {
      intakeStateSetter.stowed().accept(true);
      intakeStateSetter.collecting().accept(false);
    }
    intakeStateSetter
        .spitting()
        .accept(roller.getVoltageGoal().getSetpoint().in(Volts) == constants.extakeVoltage);

    intakeAtStow =
        intakeState.equals(IntakeState.STOW)
            || linkage
                .getPosition()
                .lte(
                    constants
                        .intakeStates
                        .get(IntakeState.STOW)
                        .getSetpoint()
                        .plus(constants.atStowTolerance));

    Logger.recordOutput(
        "Elastic/Intake/Linkage/Offset Degrees",
        String.format("%.1f", linkage.getPositionGoal().getOffset().in(Degrees)));
    Logger.recordOutput(
        "Elastic/Intake/Linkage/Angle Degrees",
        String.format("%.1f", linkage.getPositionGoal().getSetpoint().in(Degrees)));
    Logger.recordOutput(
        "Elastic/Intake/Roller/Voltage Offset", roller.getVoltageGoal().getOffset().in(Volts));
    Logger.recordOutput(
        "Elastic/Intake/Roller/Voltage Magnitude",
        Math.abs(roller.getVoltageGoal().getSetpoint().in(Volts)));
    Logger.recordOutput("Intake/At Stow", intakeAtStow);
  }

  /**
   * Sets the voltage of the top and bottom rollers of the intake subsystem. The voltage is offset
   * by the roller voltage offset stored in the robot state.
   *
   * @param voltage the voltage to set the rollers to
   * @return a command that sets the voltage of the top and bottom rollers
   */
  public Command setOverrideRollerVoltage(double voltage) {
    return Commands.runOnce(
        () -> {
          normalVoltageSetpoint.setSetpoint(Volts.of(voltage));
          overrideRoller = true;
        });
  }

  /**
   * Sets the voltage of the linkage subsystem of the intake.
   *
   * @param voltage the voltage to set the linkage to
   * @return a command that sets the voltage of the linkage
   */
  public Command setLinkageVoltage(double voltage) {
    return Commands.runOnce(() -> linkage.setVoltageGoal(Volts.of(voltage)));
  }

  public Command stopRollerOverride() {
    return Commands.runOnce(
        () -> {
          overrideRoller = false;
        });
  }

  public Command deploy() {
    return Commands.sequence(
        Commands.runOnce(
            () -> {
              intakeState = IntakeState.INTAKE;
              linkage.setPositionGoal(constants.intakeStates.get(IntakeState.INTAKE));
            }));
  }

  public Command stow() {
    return Commands.runOnce(
        () -> {
          intakeState = IntakeState.STOW;
          linkage.setPositionGoal(constants.intakeStates.get(IntakeState.STOW));
        });
  }

  public Command agitate() {
    return Commands.sequence(
            Commands.runOnce(
                () -> {
                  intakeState = IntakeState.AGITATE;
                  linkage.setPositionGoal(constants.agitateOutAngle);
                }),
            linkage
                .waitUntilLinkageAtGoal()
                .until(
                    () ->
                        linkage
                            .getTorqueCurrent()
                            .isNear(
                                Amps.of(constants.agitateOutStallCurrentAmps), Milliamps.of(500))),
            Commands.runOnce(
                () ->
                    linkage.setPositionGoal(linkage.getPosition().minus(constants.agitateTravel))),
            linkage
                .waitUntilLinkageAtGoal()
                .until(
                    () ->
                        linkage
                            .getTorqueCurrent()
                            .isNear(
                                Amps.of(constants.agitateInStallCurrentAmps), Milliamps.of(500))))
        .repeatedly();
  }

  public Command collect() {
    return Commands.parallel(deploy(), stopRollerOverride());
  }

  public Command stopCollect() {
    return stow();
  }

  public Command resetIntakeZero() {
    return Commands.runOnce(
        () -> {
          linkage.setPosition(constants.linkageConstants.arm.armParameters.minAngle());
          linkage.setPositionGoal(constants.linkageConstants.arm.armParameters.minAngle());
        });
  }

  public Transform3d getHopperWallTransform() {
    // 1. Calculate Current Pose
    final double pinLength = constants.linkageConstants.pinLength;
    final double angle = linkage.getPosition().in(Radians);
    final double currentY = Math.sin(angle) * pinLength;
    final double currentX0 = Math.cos(angle) * pinLength;
    final double currentXOff = calculateXOffset(currentY);
    Pose3d currentPose = new Pose3d(-(currentX0 + currentXOff), 0, 0, new Rotation3d(0, 0, 0));

    // 2. Calculate "Zero" Pose (at Y_MIN)
    final double zeroY = constants.linkageConstants.linkBounds.MIN();
    final double zeroAngle = Math.asin(zeroY / pinLength);
    final double zeroX0 = Math.cos(zeroAngle) * pinLength;
    final double zeroXOff = calculateXOffset(zeroY);
    Pose3d zeroPose = new Pose3d(-(zeroX0 + zeroXOff), 0, 0, new Rotation3d(0, 0, 0));

    // 3. Return the Transform (Zero -> Current)
    return currentPose.minus(zeroPose);
  }

  /** Piecewise logic for the linkage offset */
  private double calculateXOffset(double yPos) {
    final double Y_MIN = constants.linkageConstants.linkBounds.MIN();
    final double Y_PHASE_1 = constants.linkageConstants.linkBounds.PHASE_1();
    final double Y_PHASE_2 = constants.linkageConstants.linkBounds.PHASE_2();
    final double Y_MAX = constants.linkageConstants.linkBounds.MAX();

    final double RADIUS_1 = constants.linkageConstants.linkConstants.RADIUS_1();
    final double RADIUS_2 = constants.linkageConstants.linkConstants.RADIUS_2();
    final double CENTER_OFFSET = constants.linkageConstants.linkConstants.CENTER_OFFSET();

    if (yPos <= Y_PHASE_1 && yPos >= Y_MIN) {
      return Math.sqrt(Math.pow(RADIUS_1, 2) - Math.pow(yPos, 2)) - CENTER_OFFSET;
    } else if (yPos <= Y_PHASE_2 && yPos > Y_PHASE_1) {
      return 0;
    } else if (yPos <= Y_MAX && yPos > Y_PHASE_2) {
      return Math.sqrt(Math.pow(RADIUS_2, 2) - Math.pow(yPos - Y_PHASE_2, 2)) - RADIUS_2;
    }
    return 0;
  }

  public boolean atGoal() {
    return linkage.atPositionGoal() && roller.atVoltageGoal();
  }

  public Command waitUntilIntakeAtGoal() {
    return Commands.waitSeconds(GompeiLib.getLoopPeriod())
        .andThen(linkage.waitUntilLinkageAtGoal());
  }

  public Command incrementStowOffset() {
    return Commands.sequence(
        Commands.runOnce(() -> constants.intakeStates.get(IntakeState.STOW).increment()), stow());
  }

  public Command decrementStowOffset() {
    return Commands.sequence(
        Commands.runOnce(() -> constants.intakeStates.get(IntakeState.STOW).decrement()), stow());
  }

  public Command incrementCollectOffset() {
    return Commands.sequence(
        Commands.runOnce(() -> constants.intakeStates.get(IntakeState.INTAKE).increment()),
        deploy());
  }

  public Command decrementCollectOffset() {
    return Commands.sequence(
        Commands.runOnce(() -> constants.intakeStates.get(IntakeState.INTAKE).decrement()),
        deploy());
  }

  public Command increaseSpeedOffset() {
    return Commands.runOnce(overrideVoltageSetpoint::increment);
  }

  public Command decreaseSpeedOffset() {
    return Commands.runOnce(overrideVoltageSetpoint::decrement);
  }

  public Command defaultCommand() {
    Command defaultCommand =
        Commands.either(
            Commands.either(stopRollerOverride(), Commands.none(), this::atGoal),
            Commands.none(),
            () -> (intakeState.equals(IntakeState.STOW)));
    defaultCommand.addRequirements(this);
    return defaultCommand;
  }

  /** Characterizes the linkage and prints its plant and gains. */
  public Command characterizeLinkage() {
    Command characterize = linkage.characterize();
    characterize.addRequirements(this);
    return characterize;
  }

  /** The intake's constants. */
  public IntakeConstants getConstants() {
    return constants;
  }
}
