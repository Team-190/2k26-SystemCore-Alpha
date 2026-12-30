package first.robot.v1_DoomSpiral.subsystems.shooter;

import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.io.motor.outputs.Feedforward;
import edu.wpi.team190.gompeilib.logging.Trace;
import edu.wpi.team190.gompeilib.robot.mechanisms.flywheel.GenericFlywheel;
import edu.wpi.team190.gompeilib.robot.mechanisms.hood.GenericHood;
import first.robot.v1_DoomSpiral.V1_DoomSpiralRobotState;
import first.robot.v1_DoomSpiral.subsystems.shooter.V1_DoomSpiralShooterConstants.HoodGoal;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;

public class V1_DoomSpiralShooter extends SubsystemBase {

  private final GenericHood hood;

  private HoodGoal hoodGoal;

  private final GenericFlywheel flywheel;
  // Every velocity goal is written here, so the startup offset and the nudges stay on the goal the
  // flywheel follows
  private final Setpoint<AngularVelocityUnit> flywheelSetpoint;

  public V1_DoomSpiralShooter(MotorIOFactory flywheelMotors, MotorIOFactory hoodMotors) {
    setName("Shooter");

    flywheel =
        new GenericFlywheel(
            flywheelMotors, this, V1_DoomSpiralShooterConstants.SHOOT_CONSTANTS, "Flywheel");
    Angle hoodMinAngle = V1_DoomSpiralShooterConstants.HOOD_CONSTANTS.armParameters.minAngle();
    Angle hoodMaxAngle = V1_DoomSpiralShooterConstants.HOOD_CONSTANTS.armParameters.maxAngle();
    hood =
        new GenericHood(
            hoodMotors,
            this,
            "Hood",
            V1_DoomSpiralShooterConstants.HOOD_CONSTANTS,
            V1_DoomSpiralShooterConstants.HOOD_HOMING,
            new Setpoint<>(
                hoodMinAngle,
                V1_DoomSpiralShooterConstants.HOOD_CONSTANTS.positionOffsetStep,
                hoodMinAngle,
                hoodMaxAngle),
            new Setpoint<>(
                Volts.of(0),
                V1_DoomSpiralShooterConstants.HOOD_CONSTANTS.voltageOffsetStep,
                Volts.of(-12),
                Volts.of(12)));

    hoodGoal = HoodGoal.STOW;

    flywheelSetpoint = flywheel.getVelocityGoal();
    flywheelSetpoint.decrement(RadiansPerSecond.of(20));
  }

  @Trace
  public void periodic() {
    hood.periodic();
    flywheel.periodic();

    Logger.recordOutput("Shooter/Hood/Goal", hoodGoal);

    Logger.recordOutput(
        "Shooter/Hood/Goal Degrees",
        String.format("%.1f", hood.getPositionGoal().getSetpoint().in(Degrees)));
    Logger.recordOutput(
        "Shooter/Hood/Offset Degrees",
        String.format("%.1f", hood.getPositionGoal().getOffset().in(Degrees)));
    Logger.recordOutput(
        "Shooter/Flywheel/Velocity Offset",
        flywheel.getVelocityGoal().getOffset().in(RadiansPerSecond));
    Logger.recordOutput(
        "Shooter/Flywheel/Velocity Magnitude",
        (int) Math.abs(flywheel.getVelocityGoal().getSetpoint().in(RadiansPerSecond)));

    if (hoodGoal.equals(HoodGoal.SCORE) || hoodGoal.equals(HoodGoal.FEED)) {
      V1_DoomSpiralRobotState.getLedStates().setShooterPrepping(true);
      V1_DoomSpiralRobotState.getLedStates().setShooterShooting(atGoal());
    } else {
      V1_DoomSpiralRobotState.getLedStates().setShooterPrepping(false);
      V1_DoomSpiralRobotState.getLedStates().setShooterShooting(false);
    }
  }

  public Command setHoodGoal(HoodGoal goal) {
    return Commands.runOnce(
        () -> {
          hoodGoal = goal;
          hood.setPositionGoal(getHoodGoal(goal));
        });
  }

  private Angle getHoodGoal(HoodGoal goal) {
    Angle rotation =
        switch (goal) {
          case SCORE -> V1_DoomSpiralRobotState.getScoreAngle();
          case FEED -> V1_DoomSpiralRobotState.getFeedAngle();
          default -> Degrees.zero();
        };
    Logger.recordOutputMeasure("Shooter/Hood/DebugGoal", rotation);
    Logger.recordOutput("Shooter/Hood/debugGoal1", goal);
    return rotation;
  }

  public Command setOverrideHoodGoal(Angle position) {
    return Commands.runOnce(() -> hood.setPositionGoal(position))
        .andThen(Commands.runOnce(() -> hoodGoal = HoodGoal.OVERRIDE));
  }

  public Command setHoodVoltage(double volts) {
    return Commands.runOnce(() -> hood.setVoltageGoal(Volts.of(volts)));
  }

  public Command stopHood() {
    return Commands.runOnce(() -> hood.setVoltageGoal(Volts.zero()));
  }

  public Command zeroHood() {
    return hood.home().withTimeout(V1_DoomSpiralShooterConstants.HOOD_HOMING_TIMEOUT.in(Seconds));
  }

  public Command setFlywheelGoal(AngularVelocity velocityGoal) {
    return Commands.runOnce(
        () -> setFlywheelVelocity(velocityGoal, Feedforward.volts(Volts.zero())));
  }

  public Command setFlywheelGoal(AngularVelocity velocityGoal, Current feedforward) {
    return Commands.runOnce(() -> setFlywheelVelocity(velocityGoal, Feedforward.amps(feedforward)));
  }

  private void setFlywheelVelocity(AngularVelocity velocityGoal, Feedforward feedforward) {
    flywheelSetpoint.setSetpoint(velocityGoal);
    flywheel.setVelocityGoal(flywheelSetpoint, feedforward);
  }

  public Command setFlywheelVoltage(double volts) {
    return Commands.runOnce(() -> flywheel.setVoltageGoal(Volts.of(volts)));
  }

  public Command stopFlywheel() {
    return Commands.runOnce(flywheel::stop);
  }

  public Command setGoal(HoodGoal hoodGoal, double velocityRadiansPerSecond) {
    return Commands.parallel(
        setHoodGoal(hoodGoal), setFlywheelGoal(RadiansPerSecond.of(velocityRadiansPerSecond)));
  }

  public Command setGoal(HoodGoal hoodGoal, DoubleSupplier velocityRadiansPerSecond) {
    return Commands.parallel(
        Commands.run(
            () -> {
              this.hoodGoal = hoodGoal;
              hood.setPositionGoal(getHoodGoal(hoodGoal));
            }),
        Commands.run(
            () ->
                setFlywheelVelocity(
                    RadiansPerSecond.of(velocityRadiansPerSecond.getAsDouble()),
                    Feedforward.volts(Volts.zero()))));
  }

  public boolean atGoal() {
    return hood.atPositionGoal() && flywheel.atVelocityGoal();
  }

  public Command waitUntilAtGoal() {
    return hood.waitUntilAtPositionGoal().alongWith(flywheel.waitUntilAtVelocityGoal());
  }

  public Command waitUntilFlywheelAtGoal() {
    return flywheel.waitUntilAtVelocityGoal();
  }

  /** Characterizes the hood and prints its plant and gains. */
  public Command characterizeHood() {
    Command characterize = hood.characterize();
    characterize.addRequirements(this);
    return characterize;
  }

  /** Characterizes the flywheel in torque current and prints its plant and gains. */
  public Command characterizeFlywheel() {
    Command characterize = flywheel.characterizeTorque();
    characterize.addRequirements(this);
    return characterize;
  }

  public Command incrementFlywheelVelocity() {
    return Commands.runOnce(flywheelSetpoint::increment);
  }

  public Command decrementFlywheelVelocity() {
    return Commands.runOnce(flywheelSetpoint::decrement);
  }

  public Command incrementHoodAngle() {
    return Commands.runOnce(() -> hood.getPositionGoal().increment());
  }

  public Command decrementHoodAngle() {
    return Commands.runOnce(() -> hood.getPositionGoal().decrement());
  }
}
