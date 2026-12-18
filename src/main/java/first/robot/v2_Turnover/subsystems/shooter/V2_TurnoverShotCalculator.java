package first.robot.v2_Turnover.subsystems.shooter;

import edu.wpi.team190.gompeilib.math.MovingShotSolver;
import java.util.function.Function;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

/** Turnover's shot while moving, from GompeiLib's {@link MovingShotSolver}. */
public class V2_TurnoverShotCalculator {
  private static final MovingShotSolver solver = new MovingShotSolver();

  private V2_TurnoverShotCalculator() {}

  /** Forgets the solver's filter history. */
  public static void clear() {
    solver.reset();
  }

  /**
   * Solves this loop's shot. See {@link MovingShotSolver#solve}.
   *
   * @return the shot
   */
  public static ShotParameters getShotParameters(
      Pose2d robotPose,
      Translation2d targetPose,
      Transform2d robotToShooterTransform,
      ChassisVelocities robotRelativeVelocity,
      Time phaseDelay,
      Function<Distance, Time> distanceToTimeFunction,
      Function<Distance, Rotation2d> distanceToHoodFunction,
      Function<Distance, AngularVelocity> distanceToFlywheelFunction) {
    MovingShotSolver.Solution solution =
        solver.solve(
            robotPose,
            targetPose,
            robotToShooterTransform,
            robotRelativeVelocity,
            phaseDelay,
            distanceToTimeFunction,
            distanceToHoodFunction,
            distanceToFlywheelFunction);
    return new ShotParameters(
        solution.isValid(),
        solution.lookaheadPose(),
        solution.hoodAngle(),
        solution.aimVelocity(),
        solution.hoodVelocity(),
        solution.flywheelSpeed());
  }

  public record ShotParameters(
      boolean isValid,
      Pose2d adjustedRobotPose,
      Rotation2d hoodAngle,
      AngularVelocity turretVelocity,
      AngularVelocity hoodVelocity,
      AngularVelocity flywheelSpeed) {}
}
