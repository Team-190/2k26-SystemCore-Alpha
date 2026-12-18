package edu.wpi.team190.gompeilib.math;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

public class MovingShotSolverTest extends GompeiLibTestBase {
  private static final Translation2d TARGET = new Translation2d(4, 0);
  private static final Transform2d NO_OFFSET = new Transform2d();

  private final List<Double> distancesRead = new ArrayList<>();

  private Function<Distance, Time> timeOfFlight(double seconds) {
    return distance -> {
      distancesRead.add(distance.in(Meters));
      return Seconds.of(seconds);
    };
  }

  private static Function<Distance, Rotation2d> hood() {
    return distance -> Rotation2d.fromDegrees(10 * distance.in(Meters));
  }

  private static Function<Distance, AngularVelocity> flywheel() {
    return distance -> RadiansPerSecond.of(100 * distance.in(Meters));
  }

  private MovingShotSolver.Solution solve(
      MovingShotSolver solver, Pose2d pose, ChassisVelocities velocity, double tof) {
    return solver.solve(
        pose, TARGET, NO_OFFSET, velocity, Seconds.of(0), timeOfFlight(tof), hood(), flywheel());
  }

  @Test
  public void testStandingStillShootsFromWhereItIs() {
    MovingShotSolver.Solution solution =
        solve(new MovingShotSolver(), new Pose2d(), new ChassisVelocities(), 1.0);

    assertTrue(solution.isValid());
    assertEquals(new Pose2d(), solution.lookaheadPose());
    assertEquals(4.0, solution.distance().in(Meters), 1e-9);
    assertEquals(400.0, solution.flywheelSpeed().in(RadiansPerSecond), 1e-9);
    assertEquals(0.0, solution.aimVelocity().in(RadiansPerSecond), 1e-9);
    assertEquals(0.0, solution.hoodVelocity().in(RadiansPerSecond), 1e-9);
  }

  @Test
  public void testMovingShootsFromWhereItWillBeWhenTheShotLands() {
    // Strafing left at 1 m/s with a 1 s flight: it shoots from 1 m left
    MovingShotSolver.Solution solution =
        solve(new MovingShotSolver(), new Pose2d(), new ChassisVelocities(0, 1, 0), 1.0);

    assertEquals(0.0, solution.lookaheadPose().getX(), 1e-9);
    assertEquals(1.0, solution.lookaheadPose().getY(), 1e-9);
    assertEquals(new Translation2d(0, 1), solution.shooterPosition());
    assertEquals(Math.hypot(4, 1), solution.distance().in(Meters), 1e-9);
    // Moving left past a target ahead and to the right turns the line of sight clockwise, at
    // (y vx - x vy) / d^2 for the target's offset (4, -1)
    assertEquals(-4.0 / 17.0, solution.aimVelocity().in(RadiansPerSecond), 1e-9);
  }

  @Test
  public void testIteratesUntilTheDistanceSettles() {
    // Driving toward the target: each shorter distance means a shorter flight
    MovingShotSolver solver = new MovingShotSolver();
    MovingShotSolver.Solution solution =
        solver.solve(
            new Pose2d(),
            TARGET,
            NO_OFFSET,
            new ChassisVelocities(1, 0, 0),
            Seconds.of(0),
            distance -> {
              distancesRead.add(distance.in(Meters));
              return Seconds.of(0.25 * distance.in(Meters));
            },
            hood(),
            flywheel());

    // d = 4 - 0.25 d converges on 3.2
    assertEquals(3.2, solution.distance().in(Meters), 0.01);
    assertTrue(distancesRead.size() > 2);
    assertTrue(distancesRead.size() <= MovingShotSolver.Config.DEFAULT.maxIterations());
  }

  @Test
  public void testTooCloseIsInvalidAndReadsTheTablesAtTheMinimum() {
    MovingShotSolver.Solution solution =
        solve(
            new MovingShotSolver(),
            new Pose2d(3.8, 0, Rotation2d.ZERO),
            new ChassisVelocities(),
            0);

    assertFalse(solution.isValid());
    assertEquals(0.2, solution.distance().in(Meters), 1e-9);
    assertEquals(50.0, solution.flywheelSpeed().in(RadiansPerSecond), 1e-9);
    for (double distance : distancesRead) assertEquals(0.5, distance, 1e-9);
  }

  @Test
  public void testUsesTheShootersPositionNotTheRobots() {
    MovingShotSolver.Solution solution =
        new MovingShotSolver()
            .solve(
                new Pose2d(),
                TARGET,
                new Transform2d(1, 0, Rotation2d.ZERO),
                new ChassisVelocities(),
                Seconds.of(0),
                timeOfFlight(1),
                hood(),
                flywheel());
    assertEquals(3.0, solution.distance().in(Meters), 1e-9);
  }

  @Test
  public void testSmoothsTheHoodAndResets() {
    MovingShotSolver solver = new MovingShotSolver();
    Rotation2d first = solve(solver, new Pose2d(), new ChassisVelocities(), 1.0).hoodAngle();
    Rotation2d second = solve(solver, new Pose2d(), new ChassisVelocities(), 1.0).hoodAngle();

    // The table says 40 degrees; the filter approaches it
    assertTrue(first.getDegrees() > 0 && first.getDegrees() < 40);
    assertTrue(second.getDegrees() > first.getDegrees() && second.getDegrees() < 40);

    solver.reset();
    Rotation2d afterReset = solve(solver, new Pose2d(), new ChassisVelocities(), 1.0).hoodAngle();
    assertEquals(first.getDegrees(), afterReset.getDegrees(), 1e-9);
  }

  @Test
  public void testConfig() {
    MovingShotSolver.Config config = MovingShotSolver.Config.DEFAULT;
    assertEquals(0.005, config.convergenceThreshold().in(Meters), 1e-12);
    assertEquals(20, config.maxIterations());
    assertEquals(0.5, config.minDistance().in(Meters), 1e-12);
    assertEquals(0.02, config.movingLinearThreshold().in(MetersPerSecond), 1e-12);
    assertEquals(0.05, config.movingAngularThreshold().in(RadiansPerSecond), 1e-12);
    assertEquals(0.06, config.hoodTimeConstant().in(Seconds), 1e-12);
    assertEquals(5, config.hoodVelocityTaps());

    MovingShotSolver.Config built =
        MovingShotSolver.Config.builder()
            .withConvergenceThreshold(Meters.of(0.01))
            .withMaxIterations(3)
            .withMinDistance(Meters.of(1))
            .withMovingLinearThreshold(MetersPerSecond.of(0.1))
            .withMovingAngularThreshold(RadiansPerSecond.of(0.2))
            .withHoodTimeConstant(Seconds.of(0.1))
            .withHoodVelocityTaps(2)
            .build();
    assertEquals(3, built.maxIterations());
    assertEquals(1.0, built.minDistance().in(Meters), 1e-12);
    assertEquals(2, built.hoodVelocityTaps());

    assertThrows(
        IllegalArgumentException.class,
        () ->
            new MovingShotSolver.Config(
                Meters.of(0.005),
                0,
                Meters.of(0.5),
                MetersPerSecond.of(0.02),
                RadiansPerSecond.of(0.05),
                Seconds.of(0.06),
                5));
  }

  @Test
  public void testConfigRejectsNoHoodTapsAndMissingValues() {
    Distance d = Meters.of(1);
    var v = MetersPerSecond.of(0.1);
    var w = RadiansPerSecond.of(0.1);
    Time t = Seconds.of(0.1);
    assertThrows(
        IllegalArgumentException.class, () -> new MovingShotSolver.Config(d, 1, d, v, w, t, 0));
    assertThrows(
        NullPointerException.class, () -> new MovingShotSolver.Config(null, 1, d, v, w, t, 1));
    assertThrows(
        NullPointerException.class, () -> new MovingShotSolver.Config(d, 1, null, v, w, t, 1));
    assertThrows(
        NullPointerException.class, () -> new MovingShotSolver.Config(d, 1, d, null, w, t, 1));
    assertThrows(
        NullPointerException.class, () -> new MovingShotSolver.Config(d, 1, d, v, null, t, 1));
    assertThrows(
        NullPointerException.class, () -> new MovingShotSolver.Config(d, 1, d, v, w, null, 1));
  }

  @Test
  public void testTurningInPlaceCountsAsMoving() {
    // No translation, so the shot is from where it is, but the phase delay turns the robot
    MovingShotSolver.Solution solution =
        new MovingShotSolver()
            .solve(
                new Pose2d(),
                TARGET,
                NO_OFFSET,
                new ChassisVelocities(0, 0, 1),
                Seconds.of(0.5),
                timeOfFlight(1.0),
                hood(),
                flywheel());
    assertEquals(0.5, solution.lookaheadPose().getRotation().getRadians(), 1e-9);
    assertEquals(4.0, solution.distance().in(Meters), 1e-9);
  }

  @Test
  public void testStopsAtTheIterationLimitBeforeSettling() {
    MovingShotSolver.Config oneIteration =
        MovingShotSolver.Config.builder()
            .withConvergenceThreshold(Meters.of(0.005))
            .withMaxIterations(1)
            .withMinDistance(Meters.of(0.5))
            .withMovingLinearThreshold(MetersPerSecond.of(0.02))
            .withMovingAngularThreshold(RadiansPerSecond.of(0.05))
            .withHoodTimeConstant(Seconds.of(0.06))
            .withHoodVelocityTaps(5)
            .build();
    // Strafing left at 1 m/s with a 1 s flight moves the shot 1 m, far more than the threshold
    MovingShotSolver.Solution solution =
        solve(
            new MovingShotSolver(oneIteration), new Pose2d(), new ChassisVelocities(0, 1, 0), 1.0);
    assertEquals(1, distancesRead.size());
    assertEquals(1.0, solution.lookaheadPose().getY(), 1e-9);
  }
}
