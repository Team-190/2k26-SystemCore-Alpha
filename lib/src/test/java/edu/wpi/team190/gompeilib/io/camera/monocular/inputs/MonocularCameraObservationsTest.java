package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;

public class MonocularCameraObservationsTest {
  @Test
  public void testEmptyHoldsNothing() {
    MonocularCameraObservations empty = MonocularCameraObservations.EMPTY;
    assertEquals(0, empty.frames().length);
    assertEquals(0, empty.fiducials().length);
    assertEquals(0, empty.poses().length);
    assertEquals(0, empty.detections().length);
    assertEquals(0, empty.detectionClassNames().length);
  }

  @Test
  public void testDetectionsPairWithTheirClassNames() {
    MonocularCameraObservations observations =
        new MonocularCameraObservations(
            new FrameObservation[] {
              new FrameObservation(
                  1, 2.0, 0.02, 1, PipelineType.OBJECT_DETECTION, false, Pose3d.ZERO)
            },
            new FiducialObservation[] {},
            new PoseObservation[] {},
            new DetectionObservation[] {
              new DetectionObservation(1, 2.0, 0, 0.9, 0, 0, 1, -1, TargetCorners.NONE),
              new DetectionObservation(1, 2.0, 1, 0.8, 0, 0, 1, -1, TargetCorners.NONE)
            },
            new String[] {"note", "robot"});
    assertEquals(observations.detections().length, observations.detectionClassNames().length);
    assertEquals("robot", observations.detectionClassNames()[1]);
  }
}
