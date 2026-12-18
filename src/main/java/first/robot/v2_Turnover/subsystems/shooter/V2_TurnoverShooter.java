package first.robot.v2_Turnover.subsystems.shooter;

import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.logging.Trace;
import edu.wpi.team190.gompeilib.robot.mechanisms.flywheel.GenericFlywheel;
import edu.wpi.team190.gompeilib.robot.mechanisms.hood.GenericHood;
import edu.wpi.team190.gompeilib.robot.mechanisms.turret.Turret;
import first.robot.FieldConstants;
import first.robot.util.AllianceFlipUtil;
import first.robot.v2_Turnover.V2_TurnoverRobotState;
import first.robot.v2_Turnover.subsystems.shooter.V2_TurnoverShooterConstants.ShooterGoal;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.Units;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

public class V2_TurnoverShooter extends SubsystemBase {

  private final Turret turret;

  private final GenericHood hood;

  private final GenericFlywheel flywheel;
  @Getter private ShooterGoal shooterGoal;
  private V2_TurnoverRobotState.FixedShotParameters fixedShotParameters;
  private Voltage overrideTurretVoltage;
  private Voltage overrideHoodVoltage;
  private Voltage overrideFlywheelVoltage;
  private final BooleanSupplier staticShooterSupplier;

  private final Setpoint<AngleUnit> hoodSetpoint;
  private final Setpoint<AngleUnit> hoodStowSetpoint;

  private final Trigger flywheelShootingTrigger;
  private final Trigger flywheelFeedingTrigger;
  private final Trigger hoodTuckTrigger;
  private final Trigger hoodFeedingTrigger;
  private final Trigger turretFeedingTrigger;

  private double flywheelVelocityThresholdRadPerSec;

  public V2_TurnoverShooter(
      MotorIOFactory turretMotors,
      MotorIOFactory hoodMotors,
      MotorIOFactory flywheelMotors,
      Supplier<ChassisVelocities> chassisSpeedsSupplier,
      BooleanSupplier staticShooterSupplier) {
    setName("Shooter");

    hoodSetpoint =
        new Setpoint<>(
            Radians.zero(),
            V2_TurnoverShooterConstants.HOOD_CONSTANTS.positionOffsetStep,
            V2_TurnoverShooterConstants.HOOD_MIN_ANGLE,
            V2_TurnoverShooterConstants.HOOD_MAX_ANGLE);
    hoodStowSetpoint =
        new Setpoint<>(
            Radians.zero(),
            V2_TurnoverShooterConstants.HOOD_CONSTANTS.positionOffsetStep,
            V2_TurnoverShooterConstants.HOOD_MIN_ANGLE,
            V2_TurnoverShooterConstants.HOOD_MAX_ANGLE);

    flywheel =
        new GenericFlywheel(
            flywheelMotors, this, V2_TurnoverShooterConstants.SHOOT_CONSTANTS, "Flywheel");
    hood =
        new GenericHood(
            hoodMotors,
            this,
            "Hood",
            V2_TurnoverShooterConstants.HOOD_CONSTANTS,
            V2_TurnoverShooterConstants.HOOD_HOMING,
            hoodStowSetpoint,
            new Setpoint<>(
                Volts.of(0),
                V2_TurnoverShooterConstants.HOOD_CONSTANTS.voltageOffsetStep,
                Volts.of(-12),
                Volts.of(12)));

    turret =
        new Turret(
            turretMotors,
            this,
            "Turret",
            V2_TurnoverRobotState::getShootLookaheadPose,
            chassisSpeedsSupplier,
            V2_TurnoverShooterConstants.TURRET_CONSTANTS);

    shooterGoal = ShooterGoal.STOW;
    overrideTurretVoltage = Volts.of(0.0);
    overrideHoodVoltage = Volts.of(0.0);
    overrideFlywheelVoltage = Volts.of(0.0);

    fixedShotParameters = V2_TurnoverRobotState.FixedShots.HUB.getParameters();

    flywheelVelocityThresholdRadPerSec =
        V2_TurnoverShooterConstants.SHOOT_CONSTANTS
            .constraints
            .goalTolerance()
            .get()
            .in(RadiansPerSecond);

    flywheelShootingTrigger =
        new Trigger(
                () ->
                    Math.abs(
                            flywheel
                                .getVelocity()
                                .minus(flywheel.getVelocityGoal().getNewSetpoint())
                                .in(RadiansPerSecond))
                        <= flywheelVelocityThresholdRadPerSec)
            .debounce(.75, Debouncer.DebounceType.FALLING);
    flywheelFeedingTrigger =
        new Trigger(
            () ->
                Math.abs(
                        flywheel
                            .getVelocity()
                            .minus(flywheel.getVelocityGoal().getNewSetpoint())
                            .in(RadiansPerSecond))
                    <= (flywheelVelocityThresholdRadPerSec + 35));
    hoodTuckTrigger =
        new Trigger(V2_TurnoverRobotState::isShouldHoodTuck)
            .debounce(.5, Debouncer.DebounceType.FALLING);

    hoodFeedingTrigger =
        new Trigger(
            () ->
                Math.abs(
                        hood.getPosition()
                            .minus(hood.getPositionGoal().getNewSetpoint())
                            .in(Radians))
                    <= (V2_TurnoverShooterConstants.HOOD_CONSTANTS.constraints.getGoalTolerance(
                            Radians)
                        + Units.degreesToRadians(5)));

    turretFeedingTrigger =
        new Trigger(
            () ->
                Math.abs(
                        (turret.getPosition().in(Radians) % (2 * Math.PI))
                            - (turret.getPositionGoal().getNewSetpoint().in(Radians)
                                % (2 * Math.PI)))
                    <= (V2_TurnoverShooterConstants.TURRET_CONSTANTS.arm.constraints
                            .getGoalTolerance(Radians)
                        + Units.degreesToRadians(10)));

    this.staticShooterSupplier = staticShooterSupplier;
  }

  @Trace
  public void periodic() {

    if (V2_TurnoverRobotState.isIntakeAtStow()) {
      hood.setPositionGoal(hoodStowSetpoint);
      turret.setVoltageGoal(Volts.zero());
      flywheel.stop();
    } else if (hoodTuckTrigger.getAsBoolean()) {
      hood.setPositionGoal(hoodStowSetpoint);
    } else {
      switch (shooterGoal) {
        case STOW:
          hood.setPositionGoal(hoodStowSetpoint);
          hood.setPositionGoal(Radians.zero());
          flywheel.stop();
          if (RobotState.isAutonomous()) {
            turret.setFieldRelativeGoal(
                AllianceFlipUtil.apply(FieldConstants.Hub.topCenterPoint.toTranslation2d()));
          }
          break;
        case SCORE:
          hood.setPositionGoal(hoodSetpoint);
          if (!staticShooterSupplier.getAsBoolean())
            turret.setFieldRelativeGoal(
                AllianceFlipUtil.apply(FieldConstants.Hub.topCenterPoint.toTranslation2d()));
          else turret.setVoltageGoal(Volts.zero());
          hood.setPositionGoal(V2_TurnoverRobotState.getHoodAngle());
          flywheel.setVelocityGoal(V2_TurnoverRobotState.getFlywheelVelocity());
          break;
        case FEED:
          hood.setPositionGoal(hoodSetpoint);
          if (!staticShooterSupplier.getAsBoolean())
            turret.setFieldRelativeGoal(V2_TurnoverRobotState.getFeedTranslation());
          else turret.setVoltageGoal(Volts.zero());
          hood.setPositionGoal(V2_TurnoverRobotState.getHoodAngle());
          flywheel.setVelocityGoal(V2_TurnoverRobotState.getFlywheelVelocity());
          break;
        case OVERRIDE_TURRET:
          turret.setVoltageGoal(overrideTurretVoltage);
          break;
        case OVERRIDE_HOOD:
          hood.setVoltageGoal(overrideHoodVoltage);
          break;
        case OVERRIDE_FLYWHEEL:
          flywheel.setVoltageGoal(overrideFlywheelVoltage);
          break;
        case FIXED_SHOTS:
          hood.setPositionGoal(hoodSetpoint);
          turret.setPositionGoal(
              turret.angleToGoal(
                  AllianceFlipUtil.apply(FieldConstants.Hub.innerCenterPoint.toTranslation2d()),
                  new Pose2d(
                      AllianceFlipUtil.apply(fixedShotParameters.robotPosition()),
                      V2_TurnoverRobotState.getHubZonePose().getRotation())));
          hood.setPositionGoal(fixedShotParameters.hoodAngle());
          flywheel.setVelocityGoal(fixedShotParameters.flywheelSpeed());
          break;
        case ZERO:
          turret.zero();
          hood.setPositionGoal(Radians.zero());
          flywheel.stop();
          break;
        case SYSID:
        default:
          break;
      }
    }

    hood.periodic();
    flywheel.periodic();
    turret.periodic();

    Logger.recordOutput(
        "Shooter/Fixed Shot/RobotPose",
        new Pose2d(
            fixedShotParameters.robotPosition(),
            V2_TurnoverRobotState.getGlobalPose().getRotation()));

    Logger.recordOutput("Shooter/Goal", shooterGoal);
    Logger.recordOutput(
        "Shooter/Pose",
        new Pose2d(
            V2_TurnoverRobotState.getHubZonePose()
                .transformBy(
                    new Transform2d(
                        V2_TurnoverShooterConstants.TURRET_CONSTANTS.robotToTurretTransform.getX(),
                        V2_TurnoverShooterConstants.TURRET_CONSTANTS.robotToTurretTransform.getY(),
                        Rotation2d.ZERO))
                .getTranslation(),
            new Rotation2d(turret.getPosition())
                .plus(
                    V2_TurnoverShooterConstants.TURRET_CONSTANTS
                        .robotToTurretTransform
                        .getRotation()
                        .toRotation2d())
                .plus(V2_TurnoverRobotState.getGlobalPose().getRotation())));

    Logger.recordOutput(
        "Shooter/Flywheel Ready",
        V2_TurnoverRobotState.isInAllianceZone()
            ? flywheelShootingTrigger.getAsBoolean()
            : flywheelFeedingTrigger.getAsBoolean());
    Logger.recordOutput("Shooter/Should Hood Tuck", hoodTuckTrigger.getAsBoolean());

    Logger.recordOutput("Shooter/Static Turret", staticShooterSupplier.getAsBoolean());

    Logger.recordOutput(
        "Shooter/Turret At Goal",
        (V2_TurnoverRobotState.isInAllianceZone())
            ? turret.atPositionGoal()
            : turretFeedingTrigger.getAsBoolean());
    Logger.recordOutput(
        "Shooter/Hood At Goal",
        (V2_TurnoverRobotState.isInAllianceZone())
            ? hood.atPositionGoal()
            : hoodFeedingTrigger.getAsBoolean());

    Logger.recordOutput(
        "Elastic/Shooter/Flywheel/Velocity Magnitude",
        String.format("%.0f", Math.abs(flywheel.getVelocity().in(RadiansPerSecond))));
    Logger.recordOutput(
        "Elastic/Shooter/Flywheel/Velocity Threshold",
        String.format("%.0f", flywheelVelocityThresholdRadPerSec));
    Logger.recordOutput(
        "Elastic/Shooter/Flywheel/Velocity Offset",
        String.format("%.0f", flywheel.getVelocityGoal().getOffset().in(RadiansPerSecond)));

    Logger.recordOutput(
        "Elastic/Shooter/Hood/Angle", String.format("%.1f", hood.getPosition().in(Degrees)));
    Logger.recordOutput(
        "Elastic/Shooter/Hood/Angle Offset",
        String.format("%.1f", hood.getPositionGoal().getOffset().in(Degrees)));
  }

  public Command setGoal(ShooterGoal shooterGoal) {
    return this.runOnce(() -> this.shooterGoal = shooterGoal);
  }

  /** NEVER use this anywhere but auto. It will clash with other autos! */
  public Command setNonRequiringGoal(ShooterGoal shooterGoal) {
    return Commands.runOnce(() -> this.shooterGoal = shooterGoal);
  }

  public Command setGoal(Supplier<ShooterGoal> goalSupplier) {
    return this.run(() -> this.shooterGoal = goalSupplier.get());
  }

  public Command runFixedShot(V2_TurnoverRobotState.FixedShots shot) {
    return setGoal(ShooterGoal.FIXED_SHOTS)
        .alongWith(Commands.runOnce(() -> fixedShotParameters = shot.getParameters()));
  }

  public boolean atGoal() {
    return (V2_TurnoverRobotState.isInAllianceZone()
        ? (flywheelShootingTrigger.getAsBoolean()
            && hood.atPositionGoal()
            && (turret.atPositionGoal() || staticShooterSupplier.getAsBoolean()))
        : (flywheelFeedingTrigger.getAsBoolean()
            && hoodFeedingTrigger.getAsBoolean()
            && (turret.atPositionGoal() || staticShooterSupplier.getAsBoolean())));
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

  public Command preSysId() {
    return Commands.runOnce(
        () -> {
          shooterGoal = ShooterGoal.SYSID;
          overrideTurretVoltage = Volts.of(0.0);
          overrideHoodVoltage = Volts.of(0.0);
          overrideFlywheelVoltage = Volts.of(0.0);
        });
  }

  public Command characterizeTurret() {
    return Commands.sequence(preSysId(), turret.characterize());
  }

  public Command characterizeHood() {
    return Commands.sequence(preSysId(), hood.characterize());
  }

  public Command characterizeFlywheel() {
    return Commands.sequence(preSysId(), flywheel.characterizeVoltage());
  }

  public Command zero() {
    return setGoal(ShooterGoal.ZERO);
  }

  public Command incrementFlywheelVelocity() {
    return Commands.runOnce(flywheel.getVelocityGoal()::increment);
  }

  public Command decrementFlywheelVelocity() {
    return Commands.runOnce(flywheel.getVelocityGoal()::decrement);
  }

  public Command incrementFlywheelVelocityThreshold() {
    return Commands.runOnce(() -> flywheelVelocityThresholdRadPerSec += 5);
  }

  public Command decrementFlywheelVelocityThreshold() {
    return Commands.runOnce(() -> flywheelVelocityThresholdRadPerSec -= 5);
  }

  public Command incrementHoodAngle() {
    return Commands.runOnce(hoodSetpoint::increment);
  }

  public Command decrementHoodAngle() {
    return Commands.runOnce(hoodSetpoint::decrement);
  }

  public Rotation2d getTurretRotation() {
    return new Rotation2d(turret.getPosition());
  }

  public Angle getTurretPosition() {
    return turret.getPosition();
  }

  public Angle getHoodAngle() {
    return Radians.of(hood.getPosition().in(Radians));
  }

  public AngularVelocity getFlywheelVelocity() {
    return RadiansPerSecond.of(flywheel.getVelocity().in(RadiansPerSecond));
  }

  public boolean isTurretWrapping() {
    return turret.isWrapping();
  }

  public Command resetTurretZero() {
    return Commands.runOnce(() -> turret.setPosition(Radians.zero()));
  }

  public Command incrementTurretZero() {
    return Commands.runOnce(turret.getPositionGoal()::increment);
  }

  public Command decrementTurretZero() {
    return Commands.runOnce(turret.getPositionGoal()::decrement);
  }

  public Command resetHoodZero() {
    return hood.home().withTimeout(V2_TurnoverShooterConstants.HOOD_HOMING_TIMEOUT.in(Seconds));
  }

  public Command counterClockwiseSlow() {
    return Commands.runEnd(
        () -> {
          shooterGoal = ShooterGoal.OVERRIDE_TURRET;
          overrideTurretVoltage = Volts.of(2);
        },
        () -> overrideTurretVoltage = Volts.of(0));
  }

  public Command stopTurret() {
    return Commands.runOnce(
        () -> {
          overrideTurretVoltage = Volts.of(0);
          shooterGoal = ShooterGoal.OVERRIDE_TURRET;
        });
  }

  public Command clockwiseSlow() {
    return Commands.runEnd(
        () -> {
          shooterGoal = ShooterGoal.OVERRIDE_TURRET;
          overrideTurretVoltage = Volts.of(-2);
        },
        () -> overrideTurretVoltage = Volts.of(0));
  }

  public Command setHoodAngle(Angle angle) {
    return setGoal(ShooterGoal.IDLE).andThen(Commands.runOnce(() -> hood.setPositionGoal(angle)));
  }

  public Command setFlywheelVelocity(AngularVelocity velocity) {
    return setGoal(ShooterGoal.IDLE)
        .andThen(Commands.runOnce(() -> flywheel.setVelocityGoal(velocity)));
  }

  public Command setTurretGoal(Angle goal) {
    return setGoal(ShooterGoal.IDLE).andThen(Commands.runOnce(() -> turret.setPositionGoal(goal)));
  }

  public Command waitUntilTurretAtGoal() {
    return turret.waitUntilAtGoal();
  }

  public Command stopAll() {
    return Commands.parallel(
        stopTurret(),
        Commands.runOnce(() -> hood.setVoltageGoal(Volts.zero())),
        Commands.runOnce(flywheel::stop));
  }
}
