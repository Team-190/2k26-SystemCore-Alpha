package first.robot.shared.subsystems.turret;

import static org.wpilib.units.Units.Milliseconds;

import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import lombok.Builder;
import lombok.NonNull;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Time;

/**
 * A turret: an arm that turns about the robot's vertical axis. Two absolute encoders geared off its
 * ring gear can give its angle over more than one turn ({@link Turret#calculateTurretAngle}), but
 * they aren't read yet: the turret must start pointed forward.
 */
@Builder(setterPrefix = "with")
public class TurretConstants {

  /** How far ahead the turret looks at its velocity to decide it's leaving its travel. */
  public static final Time TURRET_RANGE_LOOKAHEAD = Milliseconds.of(100);

  /** The turret's motor, travel, plant, constraints and characterization. */
  @NonNull public final ArmConstants arm;

  /** The tooth counts that turn the two encoders' angles into the turret's. */
  @NonNull public final TurretAngleCalculation turretAngleCalculation;

  /** Where the turret's axis is on the robot. */
  @NonNull public final Transform3d robotToTurretTransform;

  /**
   * The feedforward that keeps the turret aimed while the robot moves: kS, kV and kA, in volts per
   * turret angular velocity.
   */
  @NonNull public final Gains<VoltageUnit, AngleUnit, AngularVelocityUnit> aimingFeedforwardGains;

  /**
   * The ring gear and the two encoder pinions' tooth counts.
   *
   * @param gear0ToothCount the ring gear's tooth count
   * @param gear1ToothCount the first encoder's pinion's tooth count
   * @param gear2ToothCount the second encoder's pinion's tooth count
   */
  @Builder(setterPrefix = "with")
  public record TurretAngleCalculation(
      int gear0ToothCount, int gear1ToothCount, int gear2ToothCount) {

    public double gear1Ratio() {
      return (double) gear0ToothCount / gear1ToothCount;
    }

    public double gear2Ratio() {
      return (double) gear0ToothCount / gear2ToothCount;
    }

    /**
     * Calculates the difference between the gear 1 ratio and gear 2 ratio.
     *
     * @return the difference between the gear 1 ratio and gear 2 ratio.
     */
    public double gearRatioDifference() {
      return gear1Ratio() - gear2Ratio();
    }
  }
}
