package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

public class PoseObservationTest {
  private static PoseObservation observation(Pose3d robotPose) {
    return new PoseObservation(
        7, 1.25, PoseSolver.MULTI_TAG, robotPose, 3, 2.5, 0.4, 1.2, 0, 0.8, 0.1, 0.2, 3.0);
  }

  @Test
  public void testWithRobotPoseChangesOnlyThePose() {
    PoseObservation original = observation(Pose3d.ZERO);
    Pose3d moved = new Pose3d(4, 2, 0, new Rotation3d(0, 0, 1));
    PoseObservation changed = original.withRobotPose(moved);

    assertEquals(moved, changed.robotPose());
    assertEquals(observation(moved), changed);
    assertEquals(Pose3d.ZERO, original.robotPose(), "the original is unchanged");
  }

  @Test
  public void testHoldsTheSolveQuality() {
    PoseObservation pose = observation(Pose3d.ZERO);
    assertEquals(7, pose.frameIndex());
    assertEquals(PoseSolver.MULTI_TAG, pose.solver());
    assertEquals(3, pose.tagCount());
    assertEquals(2.5, pose.averageTagDistanceMeters());
    assertEquals(1.2, pose.tagSpanMeters());
    assertEquals(0.8, pose.reprojectionErrorPixels());
    assertEquals(3.0, pose.reportedStdDevYawDegrees());
  }
}
