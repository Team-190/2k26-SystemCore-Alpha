package first.robot.v3_Horse.subsystems.shooter;

import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.control.constraints.AngularVelocityConstraints;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.config.SlotConfig;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.io.motor.outputs.Feedforward;
import edu.wpi.team190.gompeilib.logging.Trace;
import edu.wpi.team190.gompeilib.robot.mechanisms.flywheel.GenericFlywheel;
import edu.wpi.team190.gompeilib.robot.mechanisms.hood.GenericHood;
import first.robot.v3_Horse.V3_HorseRobotState;
import first.robot.v3_Horse.V3_HorseRobotState.FixedShotParameters;
import first.robot.v3_Horse.V3_HorseRobotState.FixedShots;
import first.robot.v3_Horse.subsystems.shooter.V3_HorseShooterConstants.ShooterGoal;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import org.wpilib.math.util.Units;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

public class V3_HorseShooter extends SubsystemBase {

  private final GenericFlywheel flywheel;
  private ShooterGoal shooterGoal;
  private boolean characterizing = false;
  // Goal most recently pushed to the flywheel and hood in periodic
  private ShooterGoal appliedGoal;

  private final GenericHood hood;
  // The angle to shoot at, which the operator trims
  private final Setpoint<AngleUnit> hoodShotSetpoint;
  // Separate from the shot angle, so the operator can trim the next shot while the hood is stowed
  private final Setpoint<AngleUnit> hoodStowSetpoint;

  private final Trigger flywheelShootingTrigger;
  private final Trigger flywheelFeedingTrigger;

  private final Trigger hoodFeedingTrigger;

  private FixedShotParameters fixedShotParameters;

  private final BooleanSupplier isHopperRunning;

  public V3_HorseShooter(
      MotorIOFactory flywheelMotors, MotorIOFactory hoodMotors, BooleanSupplier isHopperRunning) {

    this.shooterGoal = ShooterGoal.STOW;
    this.fixedShotParameters = FixedShots.FRONT_TOWER.getParameters();

    Setpoint<AngularVelocityUnit> flywheelVelocitySetpoint =
        new Setpoint<AngularVelocityUnit>(
            RadiansPerSecond.of(0.0),
            V3_HorseShooterConstants.SHOOT_CONSTANTS.velocityOffsetStep,
            V3_HorseShooterConstants.FLYWHEEL_FREE_SPEED.unaryMinus(),
            V3_HorseShooterConstants.FLYWHEEL_FREE_SPEED);
    Setpoint<VoltageUnit> flywheelVoltageSetpoint =
        new Setpoint<VoltageUnit>(
            Volts.of(0.0),
            V3_HorseShooterConstants.SHOOT_CONSTANTS.voltageOffsetStep,
            Volts.of(-12.0),
            Volts.of(12.0));

    Angle hoodMinAngle = V3_HorseShooterConstants.HOOD_CONSTANTS.armParameters.minAngle();
    hoodShotSetpoint =
        new Setpoint<AngleUnit>(
            fixedShotParameters.hoodAngle().get(),
            V3_HorseShooterConstants.HOOD_CONSTANTS.positionOffsetStep,
            hoodMinAngle,
            V3_HorseShooterConstants.HOOD_CONSTANTS.armParameters.maxAngle());
    hoodStowSetpoint =
        new Setpoint<AngleUnit>(
            hoodMinAngle,
            V3_HorseShooterConstants.HOOD_CONSTANTS.positionOffsetStep,
            hoodMinAngle,
            hoodMinAngle);
    Setpoint<VoltageUnit> hoodVoltageSetpoint =
        new Setpoint<VoltageUnit>(
            Volts.of(0.0),
            V3_HorseShooterConstants.HOOD_CONSTANTS.voltageOffsetStep,
            Volts.of(-12.0),
            Volts.of(12.0));

    this.flywheel =
        new GenericFlywheel(
            flywheelMotors,
            this,
            V3_HorseShooterConstants.SHOOT_CONSTANTS,
            "Flywheel",
            flywheelVelocitySetpoint,
            flywheelVoltageSetpoint);
    this.hood =
        new GenericHood(
            hoodMotors,
            this,
            "Hood",
            V3_HorseShooterConstants.HOOD_CONSTANTS,
            V3_HorseShooterConstants.HOOD_HOMING,
            hoodStowSetpoint,
            hoodVoltageSetpoint);

    flywheelShootingTrigger =
        new Trigger(
            () ->
                Math.abs(
                        flywheel
                            .getVelocity()
                            .minus(flywheel.getVelocityGoal().getNewSetpoint())
                            .in(RadiansPerSecond))
                    <= V3_HorseShooterConstants.SHOOT_CONSTANTS
                        .constraints
                        .goalTolerance()
                        .get()
                        .in(RadiansPerSecond));
    flywheelFeedingTrigger =
        new Trigger(
            () ->
                Math.abs(
                        flywheel
                            .getVelocity()
                            .minus(flywheel.getVelocityGoal().getNewSetpoint())
                            .in(RadiansPerSecond))
                    <= (V3_HorseShooterConstants.SHOOT_CONSTANTS
                            .constraints
                            .goalTolerance()
                            .get()
                            .in(RadiansPerSecond)
                        + 35));

    hoodFeedingTrigger =
        new Trigger(
            () ->
                Math.abs(
                        hood.getPosition()
                            .minus(hood.getPositionGoal().getNewSetpoint())
                            .in(Radians))
                    <= (V3_HorseShooterConstants.HOOD_CONSTANTS
                            .constraints
                            .goalTolerance()
                            .get()
                            .in(Radians)
                        + Units.degreesToRadians(5)));

    this.isHopperRunning = isHopperRunning;
  }

  @Trace
  public void periodic() {
    // A characterization drives the hood or flywheel itself
    if (!characterizing) {
      applyGoal();
    }

    hood.periodic();
    flywheel.periodic();
    appliedGoal = shooterGoal;

    Logger.recordOutput("Shooter/Goal", shooterGoal);

    Logger.recordOutput(
        "Shooter/Hood/Goal Degrees",
        String.format("%.1f", hood.getPositionGoal().getSetpoint().in(Degrees)));
    Logger.recordOutput(
        "Shooter/Hood/Offset Degrees",
        String.format("%.1f", hoodShotSetpoint.getOffset().in(Degrees)));
    Logger.recordOutput(
        "Shooter/Flywheel/Velocity Offset",
        flywheel.getVelocityGoal().getOffset().in(RadiansPerSecond));
    Logger.recordOutput(
        "Shooter/Flywheel/Velocity Magnitude",
        (int) Math.abs(flywheel.getVelocityGoal().getSetpoint().in(RadiansPerSecond)));

    Logger.recordOutput("Shooter/Flywheel At Goal", atGoal());

    Logger.recordOutput(
        "Shooter/Hood At Goal",
        shooterGoal == ShooterGoal.FEED
            ? hoodFeedingTrigger.getAsBoolean()
            : hood.atPositionGoal());
  }

  private Feedforward getCurrentFeedforward() {
    return Feedforward.amps(
        isHopperRunning.getAsBoolean()
            ? (flywheel
                    .getVelocity()
                    .lt(flywheel.getVelocityGoal().getSetpoint().minus(RadiansPerSecond.of(5)))
                ? V3_HorseShooterConstants.SHOOTER_FEEDFORWARD.get()
                : Amps.zero())
            : Amps.zero());
  }

  public Command setGoal(ShooterGoal shooterGoal) {
    return this.runOnce(() -> this.shooterGoal = shooterGoal);
  }

  public Command setGoal(Supplier<ShooterGoal> goalSupplier) {
    return this.run(() -> this.shooterGoal = goalSupplier.get());
  }

  public Command runFixedShot(FixedShots shot) {
    return Commands.runOnce(() -> fixedShotParameters = shot.getParameters())
        .andThen(setGoal(ShooterGoal.FIXED_SHOTS));
  }

  /** Whether the shooter is ready. Feeding has looser tolerances than every other goal. */
  public boolean atGoal() {
    return shooterGoal == appliedGoal
        && (shooterGoal == ShooterGoal.FEED
            ? (flywheelFeedingTrigger.getAsBoolean() && hoodFeedingTrigger.getAsBoolean())
            : (flywheelShootingTrigger.getAsBoolean() && hood.atPositionGoal()));
  }

  public Command waitUntilAtGoal() {
    return Commands.waitUntil(this::atGoal);
  }

  public Command waitUntilHoodAtGoal() {
    return hood.waitUntilAtPositionGoal();
  }

  public Command waitUntilFlywheelAtGoal() {
    return flywheel.waitUntilAtVelocityGoal();
  }

  /** Characterizes the hood in voltage and prints its plant and gains. */
  public Command characterizeHood() {
    return characterizing(hood.characterize(), "Characterize Hood");
  }

  /** Characterizes the flywheel in torque current and prints its plant and gains. */
  public Command characterizeFlywheel() {
    return characterizing(flywheel.characterizeTorque(), "Characterize Flywheel");
  }

  /** Characterizes the flywheel in voltage and prints its plant and gains. */
  public Command characterizeFlywheelVoltage() {
    return characterizing(flywheel.characterizeVoltage(), "Characterize Flywheel Voltage");
  }

  /**
   * Runs a command that drives the hood or flywheel itself, such as a characterization or homing,
   * while periodic leaves the hood and flywheel goals alone.
   */
  private Command characterizing(Command characterization, String name) {
    return Commands.runOnce(() -> characterizing = true)
        .andThen(characterization)
        .finallyDo(() -> characterizing = false)
        .withName(name);
  }

  private void setHoodShotAngle(Angle angle) {
    hoodShotSetpoint.setSetpoint(angle);
    hood.setPositionGoal(hoodShotSetpoint);
  }

  private void applyGoal() {
    switch (shooterGoal) {
      case STOW:
        hood.setPositionGoal(hoodStowSetpoint);
        flywheel.stop();
        break;
      case SCORE:
        setHoodShotAngle(V3_HorseRobotState.getScoreAngle());
        flywheel.setVelocityGoal(V3_HorseRobotState.getScoreVelocity(), getCurrentFeedforward());
        break;
      case FEED:
        setHoodShotAngle(V3_HorseRobotState.getFeedAngle());
        flywheel.setVelocityGoal(V3_HorseRobotState.getFeedVelocity(), getCurrentFeedforward());
        break;
      case FIXED_SHOTS:
        setHoodShotAngle(fixedShotParameters.hoodAngle().get());
        flywheel.setVelocityGoal(
            fixedShotParameters.flywheelSpeed().get(), getCurrentFeedforward());
        break;
      case ZERO:
        hood.setPositionGoal(hoodStowSetpoint);
        flywheel.stop();
        break;
      case STOP:
        hood.setPositionGoal(hoodStowSetpoint);
        flywheel.stop();
        break;
      default:
        break;
    }
  }

  public Command incrementFlywheelVelocity() {
    return Commands.runOnce(() -> flywheel.getVelocityGoal().increment());
  }

  public Command decrementFlywheelVelocity() {
    return Commands.runOnce(() -> flywheel.getVelocityGoal().decrement());
  }

  public Command incrementHoodAngle() {
    return Commands.runOnce(hoodShotSetpoint::increment);
  }

  public Command decrementHoodAngle() {
    return Commands.runOnce(hoodShotSetpoint::decrement);
  }

  public Command setHoodAngle(Angle angle) {
    return setGoal(ShooterGoal.IDLE).andThen(Commands.runOnce(() -> setHoodShotAngle(angle)));
  }

  public void setHoodGains(Gains<?, AngleUnit, AngularVelocityUnit> hoodGains) {
    hood.updateGains(SlotConfig.position(hoodGains), GainSlot.ZERO);
  }

  public void setHoodConstraints(AngularPositionConstraints constraints) {
    hood.updateConstraints(constraints);
  }

  public void setFlywheelGains(
      Gains<VoltageUnit, AngularVelocityUnit, AngularVelocityUnit> flywheelGains) {
    flywheel.updateVoltageGains(flywheelGains);
  }

  public void setFlywheelConstraints(AngularVelocityConstraints constraints) {
    flywheel.updateConstraints(constraints);
  }

  public Command setFlywheelVelocity(AngularVelocity velocity) {
    return setGoal(ShooterGoal.IDLE)
        .andThen(
            Commands.runOnce(
                () -> flywheel.setVelocityGoal(velocity, Feedforward.amps(Amps.of(0)))));
  }

  /**
   * Homes the hood against its hard stop. Homing is the hood's active control, so periodic stops
   * setting hood goals until it finishes or times out. A timeout leaves the hood's position alone.
   */
  public Command resetHoodZero() {
    return characterizing(
        hood.home().withTimeout(V3_HorseShooterConstants.HOOD_HOMING_TIMEOUT.in(Seconds)),
        "Reset Hood Zero");
  }

  public Angle getHoodAngle() {
    return Radians.of(hood.getPosition().in(Radians));
  }

  public AngularVelocity getFlywheelVelocity() {
    return RadiansPerSecond.of(flywheel.getVelocity().in(RadiansPerSecond));
  }
}
