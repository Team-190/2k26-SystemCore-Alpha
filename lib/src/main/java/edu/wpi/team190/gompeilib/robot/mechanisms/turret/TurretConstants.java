package edu.wpi.team190.gompeilib.robot.mechanisms.turret;

import static org.wpilib.units.Units.Milliseconds;

import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.io.motor.outputs.ProfileMode;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import lombok.Builder;
import lombok.NonNull;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.measure.Time;

/** A turret's constants: an arm that turns about the robot's vertical axis. */
@Builder(setterPrefix = "with")
public class TurretConstants {

  /** The turret's motor, travel, plant, constraints and characterization. */
  @NonNull public final ArmConstants arm;

  /** Where the turret's axis is on the robot. */
  @NonNull public final Transform3d robotToTurretTransform;

  /**
   * The feedforward that keeps the turret aimed while the robot moves: kS, kV and kA per turret
   * angular velocity. Its output unit must be the one the arm's position loop drives ({@link
   * ArmConstants#closedLoopOutputType}): volts for a voltage loop, amps for a torque-current loop.
   */
  @NonNull public final Gains<?, AngleUnit, AngularVelocityUnit> aimingFeedforwardGains;

  /** How far ahead the turret looks at its velocity to decide it's leaving its travel. */
  @NonNull @Builder.Default public final Time rangeLookahead = Milliseconds.of(100);

  /**
   * Whether a position goal ({@link Turret#setPositionGoal}) follows the arm's motion profile.
   * Unprofiled steps the loop straight to the goal, so a large step can overshoot and ring. Aiming
   * at a field translation is always unprofiled, since its goal moves every loop; unwrapping and
   * zeroing are always profiled.
   */
  @NonNull @Builder.Default public final ProfileMode positionProfileMode = ProfileMode.UNPROFILED;
}
