package first.robot.shared.subsystems.intake;

import edu.wpi.team190.gompeilib.control.Setpoint;
import edu.wpi.team190.gompeilib.robot.mechanisms.linkage.FourBarLinkageConstants;
import edu.wpi.team190.gompeilib.robot.mechanisms.roller.GenericRollerConstants;
import java.util.Map;
import lombok.Builder;
import lombok.NonNull;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.measure.Angle;

/**
 * An intake's constants: a roller on a four-bar linkage. Each robot builds its own and passes it to
 * {@link Intake}.
 */
@Builder(setterPrefix = "with")
public class IntakeConstants {
  /** The roller voltage while collecting fast. */
  public final double intakeVoltage;

  /** The roller voltage while collecting slowly. */
  public final double slowIntakeVoltage;

  /** The roller voltage while spitting, and while stowing. */
  public final double extakeVoltage;

  /** The roller voltage while agitating. */
  public final double agitateVoltage;

  /** The linkage voltage for moving it slowly by hand. */
  public final double linkageSlowVoltage;

  @NonNull public final GenericRollerConstants rollerConstants;

  @NonNull public final FourBarLinkageConstants linkageConstants;

  /** The linkage goal for each state. The map's setpoints carry the operator's offsets. */
  @NonNull public final Map<IntakeState, Setpoint<AngleUnit>> intakeStates;

  /** How far past stow the linkage can be and still count as stowed. */
  @NonNull public final Angle atStowTolerance;

  /** Where agitating pushes the linkage out to. */
  @NonNull public final Angle agitateOutAngle;

  /** How far agitating pulls the linkage back in from where it got to. */
  @NonNull public final Angle agitateTravel;

  /** The torque current that means agitating has pushed out against the fuel. */
  public final double agitateOutStallCurrentAmps;

  /** The torque current that means agitating has pulled back against the fuel. */
  public final double agitateInStallCurrentAmps;

  public enum IntakeState {
    STOW,
    INTAKE,
    AGITATE
  }
}
