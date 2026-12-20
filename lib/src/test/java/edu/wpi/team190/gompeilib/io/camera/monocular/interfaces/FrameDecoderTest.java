package edu.wpi.team190.gompeilib.io.camera.monocular.interfaces;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraObservations;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraTelemetry.MonocularCameraStatus;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;

public class FrameDecoderTest {
  @Test
  public void testDecodersSeeTheRawFramesPoseAndPipelines() {
    Object[] seen = new Object[3];
    FrameDecoder decoder =
        (status, robotToCamera, pipelines) -> {
          seen[0] = status.frames.length;
          seen[1] = robotToCamera;
          seen[2] = pipelines;
          return MonocularCameraObservations.EMPTY;
        };
    MonocularCameraStatus status = new MonocularCameraStatus();
    status.frames = new byte[][] {{1}, {2}};
    Pose3d pose = new Pose3d(0.1, 0, 0.4, org.wpilib.math.geometry.Rotation3d.ZERO);
    List<CameraPipeline> pipelines =
        List.of(new CameraPipeline.Stored("tags", 0, PipelineType.FIDUCIAL));

    assertSame(MonocularCameraObservations.EMPTY, decoder.decode(status, pose, pipelines));
    assertArrayEquals(new Object[] {2, pose, pipelines}, seen);
  }
}
