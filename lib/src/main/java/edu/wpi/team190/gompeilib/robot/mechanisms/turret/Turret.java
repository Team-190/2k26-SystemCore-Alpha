package edu.wpi.team190.gompeilib.robot.mechanisms.turret;

import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.config.SlotConfig;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.io.motor.outputs.Feedforward;
import edu.wpi.team190.gompeilib.io.motor.outputs.OutputType;
import edu.wpi.team190.gompeilib.io.motor.outputs.ProfileMode;
import edu.wpi.team190.gompeilib.io.physics.MechanismSim;
import edu.wpi.team190.gompeilib.logging.Trace;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.Arm;
import java.util.function.Supplier;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.CurrentUnit;
import org.wpilib.units.PerUnit;
import org.wpilib.units.Unit;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/**
 * A turret on an {@link Arm}. Positions are {@link Angle}s rather than {@link Rotation2d}s, since a
 * turret can turn more than half a turn each way and {@code Rotation2d} wraps at ±180°.
 *
 * <p>It can hold a position, run open loop in volts or torque current, or aim at a field
 * translation with a feedforward that keeps it on target while the robot moves. When it is about to
 * leave its travel while closed loop, it unwraps: it turns the long way round to the same heading,
 * then goes back to what it was doing.
 *
 * <p>The turret seeds its encoder at zero at boot, so it must start pointed forward.
 */
public class Turret {
  private final Arm arm;
  private final String aKitTopic;

  @Getter private final Setpoint<VoltageUnit> voltageGoal;
  @Getter private final Setpoint<CurrentUnit> currentGoal;
  @Getter private final Setpoint<AngleUnit> positionGoal;
  // A separate goal, so unwrapping or zeroing doesn't overwrite the position the turret returns to
  private final Setpoint<AngleUnit> internalPositionGoal;

  private Translation2d translationGoal;

  @Getter private TurretState state;
  private TurretState previousState;
  @Getter private boolean isWrapping;

  private final Supplier<Pose2d> robotPoseSupplier;
  private final Supplier<ChassisVelocities> robotVelocitySupplier;

  private final TurretConstants constants;
  private final OutputType closedLoopOutputType;

  private final SimpleMotorFeedforward feedforwardController;

  /** What the turret is doing. */
  public enum TurretState {
    IDLE,
    ZERO,
    CLOSED_LOOP_POSITION_CONTROL,
    OPEN_LOOP_VOLTAGE_CONTROL,
    OPEN_LOOP_CURRENT_CONTROL,
    CLOSED_LOOP_AUTO_AIM_CONTROL,
    UNWRAPPING
  }

  /**
   * Builds the physics model for simulating a turret. It starts at zero, where the turret seeds its
   * encoder.
   *
   * @param constants the turret's constants
   * @return the physics model
   */
  public static MechanismSim simMechanism(TurretConstants constants) {
    return Arm.simMechanism(constants.arm, Radians.zero());
  }

  /**
   * Creates a turret.
   *
   * @param motorFactory how to build the turret's motors
   * @param subsystem the subsystem that owns the turret
   * @param name the turret's name, appended to "Turret" in its log topic
   * @param robotPoseSupplier the robot's field pose, for aiming
   * @param robotVelocitySupplier the robot's robot-relative velocity, for the aiming feedforward
   * @param constants the turret's constants
   * @throws IllegalArgumentException if the aiming feedforward's output isn't the one the arm's
   *     position loop drives
   */
  public Turret(
      MotorIOFactory motorFactory,
      Subsystem subsystem,
      String name,
      Supplier<Pose2d> robotPoseSupplier,
      Supplier<ChassisVelocities> robotVelocitySupplier,
      TurretConstants constants) {
    this.constants = constants;
    closedLoopOutputType = constants.arm.closedLoopOutputType;
    OutputType feedforwardType =
        OutputType.of(constants.aimingFeedforwardGains.outputUnit()).orElse(null);
    if (feedforwardType != closedLoopOutputType) {
      throw new IllegalArgumentException(
          "The turret's aiming feedforward outputs "
              + constants.aimingFeedforwardGains.outputUnit().name()
              + ", but its position loop drives "
              + closedLoopOutputType);
    }
    aKitTopic = subsystem.getName() + "/Turret" + name;

    this.robotPoseSupplier = robotPoseSupplier;
    this.robotVelocitySupplier = robotVelocitySupplier;

    translationGoal = new Translation2d();

    state = TurretState.IDLE;
    previousState = TurretState.IDLE;
    isWrapping = false;

    Angle minAngle = constants.arm.armParameters.minAngle();
    Angle maxAngle = constants.arm.armParameters.maxAngle();
    voltageGoal =
        new Setpoint<>(Volts.of(0), constants.arm.voltageOffsetStep, Volts.of(-12), Volts.of(12));
    currentGoal = new Setpoint<>(Amps.of(0), constants.arm.currentOffsetStep);
    positionGoal =
        new Setpoint<>(Radians.zero(), constants.arm.positionOffsetStep, minAngle, maxAngle);
    internalPositionGoal = new Setpoint<>(Radians.zero(), Radians.zero(), minAngle, maxAngle);

    arm =
        new Arm(motorFactory, subsystem, "Turret" + name, constants.arm, positionGoal, voltageGoal);

    // The turret starts at zero: it must be pointed forward at boot.
    arm.setPosition(Radians.zero());

    feedforwardController = new SimpleMotorFeedforward(0.0, 0.0, 0.0);
    updateAutoAimGains(constants.aimingFeedforwardGains);
    constants.aimingFeedforwardGains.onChange(this::updateAutoAimGains);
  }

  /** Runs the turret's state machine and its arm. Call it every loop. */
  @Trace
  public void periodic() {
    Logger.recordOutput(aKitTopic + "/At Goal", atPositionGoal());
    Logger.recordOutput(aKitTopic + "/State", state.name());
    Logger.recordOutput(aKitTopic + "/Out Of Range", outOfRange());

    if (outOfRange()
        && state != TurretState.UNWRAPPING
        && state != TurretState.IDLE
        && state != TurretState.OPEN_LOOP_VOLTAGE_CONTROL
        && state != TurretState.OPEN_LOOP_CURRENT_CONTROL
        && state != TurretState.ZERO) {
      previousState = state;
      state = TurretState.UNWRAPPING;
    }

    isWrapping = state == TurretState.UNWRAPPING;
    switch (state) {
      case ZERO -> setProfiledGoal(Radians.zero());
      case UNWRAPPING -> {
        double midPointRadians =
            (constants.arm.armParameters.maxAngle().in(Radians)
                    + constants.arm.armParameters.minAngle().in(Radians))
                / 2.0;

        Angle safeTarget =
            Radians.of(
                midPointRadians
                    + Math.IEEEremainder(
                        positionGoal.getNewSetpoint().in(Radians) - midPointRadians,
                        2.0 * Math.PI));

        setProfiledGoal(safeTarget);

        if (Math.abs(getPosition().in(Degrees) - safeTarget.in(Degrees)) < 5) {
          state = (previousState == TurretState.UNWRAPPING) ? TurretState.IDLE : previousState;
          previousState = TurretState.UNWRAPPING;
        }
      }
      case CLOSED_LOOP_POSITION_CONTROL -> {
        arm.setPositionProfileMode(constants.positionProfileMode);
        arm.setPositionGoal(positionGoal, Feedforward.zero(closedLoopOutputType));
      }
      case OPEN_LOOP_VOLTAGE_CONTROL -> arm.setVoltageGoal(voltageGoal);
      case OPEN_LOOP_CURRENT_CONTROL -> arm.setCurrentGoal(currentGoal);
      case CLOSED_LOOP_AUTO_AIM_CONTROL -> {
        // The aim is within ±180°, so turn it into an angle inside the travel before the goal's
        // limits see it: a travel of 0° to 615° would otherwise clamp every negative aim to 0°.
        Angle aim =
            nearestInTravel(
                angleToGoal(translationGoal, robotPoseSupplier.get()).getMeasure(), getPosition());
        positionGoal.setSetpoint(aim);
        if (Math.abs(aim.in(Radians) - getPosition().in(Radians)) > Math.PI) {
          // The heading is only in reach the long way round: unwrap along the profile to it
          previousState = state;
          state = TurretState.UNWRAPPING;
          setProfiledGoal(aim);
        } else {
          internalPositionGoal.setSetpoint(positionGoal.getNewSetpoint());
          arm.setPositionProfileMode(ProfileMode.UNPROFILED);
          arm.setPositionGoal(
              internalPositionGoal, aimingFeedforward(calculateFeedforward(translationGoal)));
        }
      }
      default -> {}
    }

    arm.periodic();
  }

  private void setProfiledGoal(Angle goal) {
    internalPositionGoal.setSetpoint(goal);
    arm.setPositionProfileMode(ProfileMode.PROFILED);
    arm.setPositionGoal(internalPositionGoal, Feedforward.zero(closedLoopOutputType));
  }

  /** Wraps a feedforward in the position loop's base output unit as that loop's feedforward. */
  private Feedforward aimingFeedforward(double baseUnits) {
    return switch (closedLoopOutputType) {
      case VOLTAGE -> Feedforward.volts(Volts.of(baseUnits));
      case CURRENT -> Feedforward.amps(Amps.of(baseUnits));
      case DUTY_CYCLE -> Feedforward.dutyCycle(baseUnits);
    };
  }

  /**
   * The turret's angle that points it at a field translation from a robot pose.
   *
   * @param translationGoal the field translation to aim at
   * @param robotPose the robot's field pose
   * @return the turret angle, within ±180°
   */
  public Rotation2d angleToGoal(Translation2d translationGoal, Pose2d robotPose) {
    Transform2d robotToTurretTransform =
        new Transform2d(
            constants.robotToTurretTransform.getX(),
            constants.robotToTurretTransform.getY(),
            constants.robotToTurretTransform.getRotation().toRotation2d());
    Pose2d turretPose = robotPose.transformBy(robotToTurretTransform);
    Translation2d turretToTarget = translationGoal.minus(turretPose.getTranslation());
    return turretToTarget.getAngle().orElse(Rotation2d.ZERO).minus(turretPose.getRotation());
  }

  /**
   * The aiming feedforward, in the base unit of the position loop's output: the turret's angular
   * velocity that cancels the robot's motion relative to the target.
   */
  private double calculateFeedforward(Translation2d translationGoal) {
    Pose2d robotPose = robotPoseSupplier.get();
    ChassisVelocities fieldVelocity =
        robotVelocitySupplier.get().toFieldRelative(robotPose.getRotation());

    double rx = translationGoal.getX() - robotPose.getX();
    double ry = translationGoal.getY() - robotPose.getY();

    double distanceSq = (rx * rx) + (ry * ry);

    double targetOmega;
    if (distanceSq < 0.01) {
      targetOmega = 0.0;
    } else {
      targetOmega = (ry * fieldVelocity.vx - rx * fieldVelocity.vy) / distanceSq;
    }

    return feedforwardController.calculate(targetOmega - fieldVelocity.omega);
  }

  /**
   * Whether the turret is about to leave its travel, looking ahead at its velocity.
   *
   * @return whether it is about to leave its travel
   */
  public boolean outOfRange() {
    // Where the turret will be after the lookahead at its current velocity
    Angle projected =
        getPosition()
            .plus(
                Radians.of(
                    getVelocity().in(RadiansPerSecond) * constants.rangeLookahead.in(Seconds)));
    return projected.lte(constants.arm.armParameters.minAngle())
        || projected.gte(constants.arm.armParameters.maxAngle());
  }

  /**
   * Runs the turret open loop at a voltage, unless it is unwrapping.
   *
   * @param volts the voltage
   */
  public void setVoltageGoal(Voltage volts) {
    if (state != TurretState.UNWRAPPING) {
      state = TurretState.OPEN_LOOP_VOLTAGE_CONTROL;
      voltageGoal.setSetpoint(volts);
    }
  }

  /**
   * Runs the turret open loop at a torque current, unless it is unwrapping.
   *
   * @param current the torque current
   */
  public void setCurrentGoal(Current current) {
    if (state != TurretState.UNWRAPPING) {
      state = TurretState.OPEN_LOOP_CURRENT_CONTROL;
      currentGoal.setSetpoint(current);
    }
  }

  /**
   * Drives the turret to an angle, unless it is unwrapping. It follows the arm's profile if {@link
   * TurretConstants#positionProfileMode} says to.
   *
   * @param goal the angle, over more than one turn
   */
  public void setPositionGoal(Angle goal) {
    if (state != TurretState.UNWRAPPING) {
      state = TurretState.CLOSED_LOOP_POSITION_CONTROL;
      positionGoal.setSetpoint(goal);
    }
  }

  /**
   * Drives the turret to an angle within ±180°, unless it is unwrapping.
   *
   * @param goal the angle
   */
  public void setPositionGoal(Rotation2d goal) {
    setPositionGoal(goal.getMeasure());
  }

  /** Drives the turret back to zero along its profile. */
  public void zero() {
    state = TurretState.ZERO;
  }

  /**
   * Tells the turret's encoder where the turret is.
   *
   * @param position the turret's angle
   */
  public void setPosition(Angle position) {
    arm.setPosition(position);
  }

  /**
   * Returns a command that stops driving the turret: a 0 V goal.
   *
   * @return the command
   */
  public Command stopTurret() {
    return Commands.runOnce(() -> setVoltageGoal(Volts.zero()));
  }

  /**
   * Whether the turret is at the goal it is driving to now.
   *
   * @return whether it is at its goal
   */
  public boolean atPositionGoal() {
    return arm.atPositionGoal();
  }

  /**
   * Whether the turret is at an angle, within its goal tolerance.
   *
   * @param positionReference the angle
   * @return whether it is there
   */
  public boolean atPositionGoal(Angle positionReference) {
    return arm.atPositionGoal(positionReference);
  }

  /**
   * Whether the turret is at its voltage goal.
   *
   * @return whether it is at its voltage goal
   */
  public boolean atVoltageGoal() {
    return arm.atVoltageGoal();
  }

  /**
   * Whether the turret is at its torque-current goal.
   *
   * @return whether it is at its torque-current goal
   */
  public boolean atCurrentGoal() {
    return arm.atCurrentGoal();
  }

  /**
   * Returns a command that waits until the turret is at its position goal.
   *
   * @return the command
   */
  public Command waitUntilAtGoal() {
    return arm.waitUntilAtPositionGoal();
  }

  /**
   * Returns a command that sets a zero goal and stops the turret, then tells its encoder it's at
   * zero.
   *
   * @return the command
   */
  public Command reset() {
    return Commands.runOnce(() -> setPositionGoal(Radians.zero()))
        .andThen(stopTurret())
        .finallyDo(() -> arm.setPosition(Radians.zero()));
  }

  /**
   * Aims the turret at a field translation, unless it is unwrapping.
   *
   * @param goal the field translation
   */
  public void setFieldRelativeGoal(Translation2d goal) {
    if (state != TurretState.UNWRAPPING) state = TurretState.CLOSED_LOOP_AUTO_AIM_CONTROL;
    translationGoal = goal;
  }

  /**
   * Characterizes the turret in its config's unit and prints its plant and gains. The legs stop
   * short of the turret's travel.
   *
   * @return the command
   */
  public Command characterize() {
    return Commands.runOnce(() -> state = TurretState.IDLE).andThen(arm.characterize());
  }

  /**
   * The angle for a heading that is inside the turret's travel and nearest a reference. If no angle
   * for the heading is inside the travel, the nearest one, clamped to the travel.
   */
  private Angle nearestInTravel(Angle heading, Angle reference) {
    double min = constants.arm.armParameters.minAngle().in(Radians);
    double max = constants.arm.armParameters.maxAngle().in(Radians);
    double ref = reference.in(Radians);
    double closest = ref + Math.IEEEremainder(heading.in(Radians) - ref, 2.0 * Math.PI);
    // The nearest angle, then a turn either side of it. None of those is nearer than the nearest,
    // and the travel is one span, so if the nearest is outside it at most one of the others is
    // inside: the first inside is the nearest inside.
    for (double candidate :
        new double[] {closest, closest - 2.0 * Math.PI, closest + 2.0 * Math.PI}) {
      if (candidate >= min && candidate <= max) {
        return Radians.of(candidate);
      }
    }
    return Radians.of(Math.max(min, Math.min(max, closest)));
  }

  /**
   * Replaces the position loop's slot 0 gains.
   *
   * @param gains the gains, in volts, amps or duty cycle per turret angle
   */
  public void updateGains(Gains<?, AngleUnit, AngularVelocityUnit> gains) {
    arm.updateGains(SlotConfig.position(gains), GainSlot.ZERO);
  }

  /**
   * Replaces the turret's profile constraints.
   *
   * @param constraints the constraints
   */
  public void updateConstraints(AngularPositionConstraints constraints) {
    arm.updateConstraints(constraints);
  }

  /**
   * Replaces the aiming feedforward's gains.
   *
   * @param gains the gains, in the position loop's output unit per turret angular velocity
   */
  public void updateAutoAimGains(Gains<?, AngleUnit, AngularVelocityUnit> gains) {
    setFeedforwardGains(gains);
  }

  private <O extends Unit> void setFeedforwardGains(
      Gains<O, AngleUnit, AngularVelocityUnit> gains) {
    O output = gains.baseOutputUnit();
    feedforwardController.setKs(gains.getKS(output));
    feedforwardController.setKv(gains.getKV(PerUnit.combine(output, RadiansPerSecond)));
    feedforwardController.setKa(gains.getKA(PerUnit.combine(output, RadiansPerSecondPerSecond)));
  }

  /**
   * Returns the turret's angle, over more than one turn.
   *
   * @return the angle
   */
  public Angle getPosition() {
    return Radians.of(arm.getPosition().in(Radians));
  }

  /**
   * Returns the turret's angular velocity.
   *
   * @return the angular velocity
   */
  public AngularVelocity getVelocity() {
    return RadiansPerSecond.of(arm.getVelocity().in(RadiansPerSecond));
  }
}
