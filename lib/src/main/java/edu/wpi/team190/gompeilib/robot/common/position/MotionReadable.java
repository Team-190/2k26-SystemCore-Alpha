package edu.wpi.team190.gompeilib.robot.common.position;

import edu.wpi.team190.gompeilib.robot.common.core.Mechanism;
import edu.wpi.team190.gompeilib.robot.common.core.MechanismConversion;
import org.wpilib.units.Measure;
import org.wpilib.units.Unit;

/**
 * A mechanism whose position and velocity can be read in its own units.
 *
 * @param <P> the mechanism's position unit
 * @param <V> the mechanism's velocity unit
 */
public interface MotionReadable<P extends Unit, V extends Unit> extends Mechanism {
  /**
   * Returns the mechanism's conversion to the motors' gearbox output.
   *
   * @return the conversion
   */
  MechanismConversion<P, V, ?> conversion();

  default Measure<P> getPosition() {
    return conversion().fromMotorPosition(motors().leader().feedback.position);
  }

  default Measure<V> getVelocity() {
    return conversion().fromMotorVelocity(motors().leader().feedback.velocity);
  }

  /**
   * Returns the velocity the active profile is commanding, in the mechanism's unit.
   *
   * @return the profiled velocity
   */
  default Measure<V> getVelocitySetpoint() {
    return conversion()
        .fromMotorVelocity(motors().leader().closedLoop.closedLoopPositionReferenceSlope);
  }
}
