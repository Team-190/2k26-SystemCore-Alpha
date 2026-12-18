package first.robot.v0_Funky.subsystems.shooter;

import static org.wpilib.units.Units.Volts;

import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.robot.mechanisms.flywheel.GenericFlywheel;
import edu.wpi.team190.gompeilib.robot.mechanisms.turret.Turret;
import first.robot.v0_Funky.V0_FunkyRobotState;
import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.Voltage;

public class V0_FunkyShooter extends SubsystemBase {
  private final GenericFlywheel flywheel;
  private final Turret turret;

  public V0_FunkyShooter(MotorIOFactory flywheelMotors, MotorIOFactory turretMotors) {
    setName("Shooter");
    flywheel =
        new GenericFlywheel(
            flywheelMotors, this, V0_FunkyShooterConstants.SHOOT_CONSTANTS, "Flywheel 1");
    turret =
        new Turret(
            turretMotors,
            this,
            "",
            V0_FunkyRobotState::getGlobalPose,
            V0_FunkyRobotState::getChassisVelocities,
            V0_FunkyShooterConstants.TURRET_CONSTANTS);
  }

  @Override
  public void periodic() {
    flywheel.periodic();
    turret.periodic();
  }

  public void setVoltage(double volts) {
    flywheel.setVoltageGoal(Volts.of(volts));
  }

  public Command setTurretVoltage(Voltage volts) {
    return this.run(() -> turret.setVoltageGoal(volts));
  }

  public Command setTurretGoal(Rotation2d goal) {
    return this.run(() -> turret.setPositionGoal(goal));
  }

  public Command setTurretGoal(Supplier<Rotation2d> goal) {
    return this.run(() -> turret.setPositionGoal(goal.get()));
  }

  public Command setTurretGoalPose(Supplier<Translation2d> goal) {
    return this.run(() -> turret.setFieldRelativeGoal(goal.get()));
  }

  public Command waitUntilAtGoal() {
    return turret.waitUntilAtGoal().alongWith(flywheel.waitUntilAtVelocityGoal());
  }

  /** Characterizes the turret and prints its plant and gains. */
  public Command characterizeTurret() {
    Command characterize = turret.characterize();
    characterize.addRequirements(this);
    return characterize;
  }
}
