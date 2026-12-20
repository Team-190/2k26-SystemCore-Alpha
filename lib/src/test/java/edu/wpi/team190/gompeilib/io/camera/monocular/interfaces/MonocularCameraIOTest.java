package edu.wpi.team190.gompeilib.io.camera.monocular.interfaces;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraMount;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraObservations;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraTelemetry;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.MonocularCameraRequest;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;

public class MonocularCameraIOTest {
  private static final FrameDecoder DECODER =
      (status, robotToCamera, pipelines) -> MonocularCameraObservations.EMPTY;
  private static final MonocularCameraCapabilities CAPABILITIES =
      new MonocularCameraCapabilities(true, true, false, true);

  @Test
  public void testDefaultsReportNothing() {
    MonocularCameraIO io =
        new MonocularCameraIO() {
          @Override
          public void setControl(MonocularCameraRequest request) {}

          @Override
          public FrameDecoder decoder() {
            return DECODER;
          }
        };
    assertEquals(MonocularCameraCapabilities.NONE, io.capabilities());
    assertDoesNotThrow(() -> io.updateInputs(new MonocularCameraTelemetry()));
  }

  @Test
  public void testReplayKeepsTheLoggedCamerasDecoderAndCapabilities() {
    MonocularCameraIO replay = MonocularCameraIO.replay(DECODER, CAPABILITIES);
    assertSame(DECODER, replay.decoder());
    assertEquals(CAPABILITIES, replay.capabilities());
  }

  @Test
  public void testReplayReadsNothingAndAppliesNoRequests() {
    MonocularCameraIO replay = MonocularCameraIO.replay(DECODER, CAPABILITIES);
    MonocularCameraTelemetry telemetry = new MonocularCameraTelemetry();
    telemetry.status.frames = new byte[][] {{1, 2}};

    replay.updateInputs(telemetry);
    assertEquals(1, telemetry.status.frames.length, "logged frames are left for replay to fill");
    assertDoesNotThrow(() -> replay.setControl(new MonocularCameraRequest.SetThrottle(5)));
    assertDoesNotThrow(() -> replay.setControl(new MonocularCameraRequest.TriggerSnapshot()));
  }

  @Test
  public void testReplayFactoryBuildsReplayCameras() {
    MonocularCameraConfig config =
        MonocularCameraConfig.builder()
            .withName("limelight-front")
            .withMount(new CameraMount.Fixed(Pose3d.ZERO))
            .withPipelines(List.of(new CameraPipeline.Stored("tags", 0, PipelineType.FIDUCIAL)))
            .build();
    MonocularCameraIO replay =
        MonocularCameraIO.replayFactory(DECODER, CAPABILITIES).create(config);
    assertSame(DECODER, replay.decoder());
    assertEquals(CAPABILITIES, replay.capabilities());
  }
}
