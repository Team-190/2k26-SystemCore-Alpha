package edu.wpi.team190.gompeilib.io.camera.monocular.interfaces;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraMount;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FrameObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraTelemetry;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.MonocularCameraRequest;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;

public class MonocularCameraIOTest {
  private static final MonocularCameraCapabilities CAPABILITIES =
      new MonocularCameraCapabilities(true, true, false, true);

  @Test
  public void testDefaultsReportNothing() {
    MonocularCameraIO io =
        new MonocularCameraIO() {
          @Override
          public void setControl(MonocularCameraRequest request) {}
        };
    assertEquals(MonocularCameraCapabilities.NONE, io.capabilities());
    assertDoesNotThrow(() -> io.updateInputs(new MonocularCameraTelemetry()));
  }

  @Test
  public void testReplayKeepsTheLoggedCamerasCapabilities() {
    MonocularCameraIO replay = MonocularCameraIO.replay(CAPABILITIES);
    assertEquals(CAPABILITIES, replay.capabilities());
  }

  @Test
  public void testReplayReadsNothingAndAppliesNoRequests() {
    MonocularCameraIO replay = MonocularCameraIO.replay(CAPABILITIES);
    MonocularCameraTelemetry telemetry = new MonocularCameraTelemetry();
    telemetry.frames.frames =
        new FrameObservation[] {
          new FrameObservation(1, 0, 0, 0, PipelineType.FIDUCIAL, false, Pose3d.ZERO)
        };

    replay.updateInputs(telemetry);
    assertEquals(1, telemetry.frames.frames.length, "logged frames are left alone");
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
    MonocularCameraIO replay = MonocularCameraIO.replayFactory(CAPABILITIES).create(config);
    assertEquals(CAPABILITIES, replay.capabilities());
  }
}
