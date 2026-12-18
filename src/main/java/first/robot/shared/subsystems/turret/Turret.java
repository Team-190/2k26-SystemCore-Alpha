package first.robot.shared.subsystems.turret;

import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.control.constraints.AngularPositionConstraints;
import edu.wpi.team190.gompeilib.io.motor.config.GainSlot;
import edu.wpi.team190.gompeilib.io.motor.config.SlotConfig;
import edu.wpi.team190.gompeilib.io.motor.interfaces.MotorIOFactory;
import edu.wpi.team190.gompeilib.io.motor.outputs.Feedforward;
import edu.wpi.team190.gompeilib.io.motor.outputs.ProfileMode;
import edu.wpi.team190.gompeilib.io.physics.MechanismSim;
import edu.wpi.team190.gompeilib.io.physics.PlantMechanismSim;
import edu.wpi.team190.gompeilib.logging.Trace;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.Arm;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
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
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

/**
 * A turret on a GompeiLib {@link Arm}. Positions are {@link Angle}s rather than {@link
 * Rotation2d}s, since the turret turns more than half a turn each way and {@code Rotation2d} wraps
 * at ±180°.
 *
 * <p>When it is about to leave its travel while aiming, it unwraps: it turns the long way round to
 * the same field heading, then goes back to what it was doing.
 */
public class Turret {
  private final Arm arm;
  private final String aKitTopic;

  @Getter private final Setpoint<VoltageUnit> voltageGoal;
  @Getter private final Setpoint<AngleUnit> positionGoal;
  // A separate goal, so unwrapping or zeroing doesn't overwrite the position the turret returns to
  private final Setpoint<AngleUnit> internalPositionGoal;

  private Translation2d translationGoal;

  private TurretState state;
  private TurretState previousState;
  @Getter private boolean isWrapping;

  private final Supplier<Pose2d> robotPoseSupplier;
  private final Supplier<ChassisVelocities> robotVelocitySupplier;

  private final TurretConstants constants;

  private final SimpleMotorFeedforward feedforwardController;

  /** What the turret is doing. */
  public enum TurretState {
    IDLE,
    ZERO,
    CLOSED_LOOP_POSITION_CONTROL,
    OPEN_LOOP_VOLTAGE_CONTROL,
    CLOSED_LOOP_AUTO_AIM_CONTROL,
    UNWRAPPING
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
   */
  /**
   * The turret's physics sim. Unlike {@link Arm#simMechanism}, which starts the arm at its minimum
   * angle, it starts the turret at zero, where the turret seeds its encoder, so the sim and the
   * encoder agree from the first loop.
   *
   * @param constants the turret's constants
   * @return the turret's physics sim
   */
  public static MechanismSim simMechanism(TurretConstants constants) {
    ArmConstants.ArmParameters parameters = constants.arm.armParameters;
    return new PlantMechanismSim(
        parameters.armGearbox(),
        constants.arm.motor.gearRatio,
        parameters.plant(),
        parameters.minAngle(),
        parameters.maxAngle(),
        Radians.zero());
  }

  public Turret(
      MotorIOFactory motorFactory,
      Subsystem subsystem,
      String name,
      Supplier<Pose2d> robotPoseSupplier,
      Supplier<ChassisVelocities> robotVelocitySupplier,
      TurretConstants constants) {
    this.constants = constants;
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
    positionGoal =
        new Setpoint<>(Radians.zero(), constants.arm.positionOffsetStep, minAngle, maxAngle);
    internalPositionGoal = new Setpoint<>(Radians.zero(), Radians.zero(), minAngle, maxAngle);

    arm =
        new Arm(motorFactory, subsystem, "Turret" + name, constants.arm, positionGoal, voltageGoal);

    // The turret starts at zero: it must be pointed forward at boot.
    arm.setPosition(Radians.zero());

    feedforwardController =
        new SimpleMotorFeedforward(
            constants.aimingFeedforwardGains.getKS(Volts),
            constants.aimingFeedforwardGains.getKV(VoltsPerRadianPerSecond),
            constants.aimingFeedforwardGains.getKA(VoltsPerRadianPerSecondSquared));
    constants.aimingFeedforwardGains.onChange(this::updateAutoAimGains);
  }

  @Trace
  public void periodic() {
    Logger.recordOutput(aKitTopic + "/At Goal", atPositionGoal());
    Logger.recordOutput(aKitTopic + "/State", state.name());
    Logger.recordOutput(aKitTopic + "/Out Of Range", outOfRange());

    if (outOfRange()
        && state != TurretState.UNWRAPPING
        && state != TurretState.IDLE
        && state != TurretState.OPEN_LOOP_VOLTAGE_CONTROL
        && state != TurretState.ZERO) {
      previousState = state;
      state = TurretState.UNWRAPPING;
    }

    isWrapping = state == TurretState.UNWRAPPING;
    switch (state) {
      case ZERO -> setProfiledGoal(Radians.zero(), Volts.zero());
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

        setProfiledGoal(safeTarget, Volts.zero());

        if (Math.abs(getPosition().in(Degrees) - safeTarget.in(Degrees)) < 5) {
          state = (previousState == TurretState.UNWRAPPING) ? TurretState.IDLE : previousState;
          previousState = TurretState.UNWRAPPING;
        }
      }
      case CLOSED_LOOP_POSITION_CONTROL -> {
        arm.setPositionProfileMode(ProfileMode.UNPROFILED);
        arm.setPositionGoal(positionGoal);
      }
      case OPEN_LOOP_VOLTAGE_CONTROL -> arm.setVoltageGoal(voltageGoal);
      case CLOSED_LOOP_AUTO_AIM_CONTROL -> {
        positionGoal.setSetpoint(
            angleToGoal(translationGoal, robotPoseSupplier.get()).getMeasure());
        internalPositionGoal.setSetpoint(
            findClosest(Radians.of(positionGoal.getNewSetpoint().in(Radians)), getPosition()));
        arm.setPositionProfileMode(ProfileMode.UNPROFILED);
        arm.setPositionGoal(
            internalPositionGoal,
            Feedforward.volts(Volts.of(calculateFeedforwardVoltage(translationGoal))));
      }
      default -> {}
    }

    arm.periodic();
  }

  private void setProfiledGoal(Angle goal, Voltage feedforward) {
    internalPositionGoal.setSetpoint(goal);
    arm.setPositionProfileMode(ProfileMode.PROFILED);
    arm.setPositionGoal(internalPositionGoal, Feedforward.volts(feedforward));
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

  private double calculateFeedforwardVoltage(Translation2d translationGoal) {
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

  /** Whether the turret is about to leave its travel, looking ahead at its velocity. */
  public boolean outOfRange() {
    Angle lookahead =
        Radians.of(
            getVelocity().in(RadiansPerSecond)
                * TurretConstants.TURRET_RANGE_LOOKAHEAD.in(Seconds));
    return getPosition().lte(constants.arm.armParameters.minAngle().plus(lookahead))
        || getPosition().gte(constants.arm.armParameters.maxAngle().minus(lookahead));
  }

  public void setVoltageGoal(Voltage volts) {
    if (state != TurretState.UNWRAPPING) {
      state = TurretState.OPEN_LOOP_VOLTAGE_CONTROL;
      voltageGoal.setSetpoint(volts);
    }
  }

  public void setPositionGoal(Angle goal) {
    if (state != TurretState.UNWRAPPING) {
      state = TurretState.CLOSED_LOOP_POSITION_CONTROL;
      positionGoal.setSetpoint(goal);
    }
  }

  public void setPositionGoal(Rotation2d goal) {
    setPositionGoal(goal.getMeasure());
  }

  public void zero() {
    state = TurretState.ZERO;
  }

  public void setPosition(Angle position) {
    arm.setPosition(position);
  }

  public Command stopTurret() {
    return Commands.runOnce(() -> setVoltageGoal(Volts.zero()));
  }

  /** Whether the turret is at the goal it is driving to now. */
  public boolean atPositionGoal() {
    return arm.atPositionGoal();
  }

  public boolean atPositionGoal(Angle positionReference) {
    return arm.atPositionGoal(positionReference);
  }

  public boolean atVoltageGoal() {
    return arm.atVoltageGoal();
  }

  public Command waitUntilAtGoal() {
    return arm.waitUntilAtPositionGoal();
  }

  public Command reset() {
    return Commands.runOnce(() -> setPositionGoal(Radians.zero()))
        .andThen(stopTurret())
        .finallyDo(() -> arm.setPosition(Radians.zero()));
  }

  public void setFieldRelativeGoal(Translation2d goal) {
    if (state != TurretState.UNWRAPPING) state = TurretState.CLOSED_LOOP_AUTO_AIM_CONTROL;
    translationGoal = goal;
  }

  /**
   * Characterizes the turret in its config's unit and prints its plant and gains. The legs stop
   * short of the turret's travel.
   */
  public Command characterize() {
    return Commands.runOnce(() -> state = TurretState.IDLE).andThen(arm.characterize());
  }

  private static Angle findClosest(Angle target, Angle current) {
    double currentRad = current.in(Radians);
    double diff = target.in(Radians) - currentRad;
    return Radians.of(currentRad + Math.IEEEremainder(diff, 2 * Math.PI));
  }

  /**
   * Calculates the turret's angle from its two encoders' angles with the Chinese Remainder Theorem.
   *
   * @param e1 the first encoder's angle
   * @param e2 the second encoder's angle
   * @param gearRatios the tooth counts
   * @return the turret's angle, from 0 to {@code g1 * g2 / g0} turns
   */
  public static Angle calculateTurretAngle(
      Angle e1, Angle e2, TurretConstants.TurretAngleCalculation gearRatios) {

    // Get encoder positions in rotations (0 to 1), using full floating point precision
    double e1Rotations = e1.in(Rotations) % 1.0;
    if (e1Rotations < 0) {
      e1Rotations += 1.0;
    }

    double e2Rotations = e2.in(Rotations) % 1.0;
    if (e2Rotations < 0) {
      e2Rotations += 1.0;
    }

    // Calculate difference (preserving full precision), normalized to [0, 1)
    double diff = (e1Rotations - e2Rotations) % 1.0;
    if (diff < 0) {
      diff += 1.0;
    }

    // Direct calculation: θ = Δ * (g1*g2/g0)
    double turretRotations =
        diff
            * gearRatios.gear1ToothCount()
            * gearRatios.gear2ToothCount()
            / (double) gearRatios.gear0ToothCount();

    return Rotations.of(turretRotations);
  }

  public void updateGains(Gains<?, AngleUnit, AngularVelocityUnit> gains) {
    arm.updateGains(SlotConfig.position(gains), GainSlot.ZERO);
  }

  public void updateConstraints(AngularPositionConstraints constraints) {
    arm.updateConstraints(constraints);
  }

  public void updateAutoAimGains(Gains<VoltageUnit, AngleUnit, AngularVelocityUnit> gains) {
    feedforwardController.setKs(gains.getKS(Volts));
    feedforwardController.setKv(gains.getKV(VoltsPerRadianPerSecond));
    feedforwardController.setKa(gains.getKA(VoltsPerRadianPerSecondSquared));
  }

  /** The turret's angle, over more than one turn. */
  public Angle getPosition() {
    return Radians.of(arm.getPosition().in(Radians));
  }

  public AngularVelocity getVelocity() {
    return RadiansPerSecond.of(arm.getVelocity().in(RadiansPerSecond));
  }
}
