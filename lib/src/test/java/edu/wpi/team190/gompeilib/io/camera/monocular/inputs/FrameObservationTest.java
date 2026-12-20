package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

public class FrameObservationTest {
  @Test
  public void testWithRobotToCameraChangesOnlyTheCameraPose() {
    FrameObservation frame =
        new FrameObservation(3, 4.5, 0.025, 2, PipelineType.FIDUCIAL, true, Pose3d.ZERO);
    Pose3d turned = new Pose3d(0.2, 0, 0.5, new Rotation3d(0, 0, Math.PI / 2));
    FrameObservation moved = frame.withRobotToCamera(turned);

    assertEquals(turned, moved.robotToCamera());
    assertEquals(
        new FrameObservation(3, 4.5, 0.025, 2, PipelineType.FIDUCIAL, true, turned), moved);
    assertEquals(Pose3d.ZERO, frame.robotToCamera(), "the original is unchanged");
  }
}
