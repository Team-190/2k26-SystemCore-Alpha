package edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public class AutoPathControllerTest extends GompeiLibTestBase {
  /** The output for a robot 1 m behind and 0.5 rad clockwise of a stationary path point. */
  private static ChassisVelocities output(AutoPathController controller) {
    PathPlannerTrajectoryState target = new PathPlannerTrajectoryState();
    target.fieldSpeeds = new ChassisVelocities();
    target.pose = new Pose2d(1.0, 0.0, Rotation2d.fromRadians(0.5));
    controller.reset(Pose2d.ZERO, new ChassisVelocities());
    return controller.calculateRobotRelativeSpeeds(Pose2d.ZERO, target);
  }

  @Test
  public void testFollowsGainChanges() {
    AutoPathController controller =
        new AutoPathController(new PIDConstants(5.0, 0.0), new PIDConstants(4.0, 0.0));
    assertTrue(controller.isHolonomic());
    assertEquals(5.0, output(controller).vx, 1e-9);
    assertEquals(2.0, output(controller).omega, 1e-9);

    controller.setGains(new PIDConstants(3.0, 0.0), new PIDConstants(8.0, 0.0));
    assertEquals(3.0, output(controller).vx, 1e-9);
    assertEquals(4.0, output(controller).omega, 1e-9);
  }
}
