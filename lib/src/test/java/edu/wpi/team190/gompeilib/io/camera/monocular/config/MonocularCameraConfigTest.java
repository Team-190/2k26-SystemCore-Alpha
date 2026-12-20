package edu.wpi.team190.gompeilib.io.camera.monocular.config;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.Seconds;

import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.InternalIMUMode;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;

public class MonocularCameraConfigTest {
  private static final List<CameraPipeline> PIPELINES =
      List.of(new CameraPipeline.Stored("tags", 0, PipelineType.FIDUCIAL));

  private static MonocularCameraConfig.MonocularCameraConfigBuilder builder() {
    return MonocularCameraConfig.builder()
        .withName("limelight-front")
        .withMount(new CameraMount.Fixed(Pose3d.ZERO))
        .withPipelines(PIPELINES);
  }

  @Test
  public void testLifecycleDefaultsMatchTheOldLimelightCamera() {
    MonocularCameraConfig config = builder().build();
    assertFalse(config.rewindEnabled);
    assertEquals(165.0, config.rewindClipLength.in(Seconds), 1e-9);
    assertEquals(190, config.disabledThrottle);
    assertEquals(InternalIMUMode.EXTERNAL_SEED_INTERNAL, config.disabledIMUMode);
    assertEquals(InternalIMUMode.INTERNAL_EXTERNAL_ASSIST, config.enabledIMUMode);
    assertEquals(0.001, config.imuAssistAlpha);
  }

  @Test
  public void testToBuilderKeepsEveryField() {
    MonocularCameraConfig config =
        builder().withRewindEnabled(true).withDisabledThrottle(50).build();
    MonocularCameraConfig renamed = config.toBuilder().withName("limelight-back").build();
    assertEquals("limelight-back", renamed.name);
    assertSame(config.mount, renamed.mount);
    assertEquals(PIPELINES, renamed.pipelines);
    assertTrue(renamed.rewindEnabled);
    assertEquals(50, renamed.disabledThrottle);
  }

  @Test
  public void shouldRequireNameMountAndPipelines() {
    assertThrows(NullPointerException.class, () -> builder().withName(null).build());
    assertThrows(NullPointerException.class, () -> builder().withMount(null).build());
    assertThrows(NullPointerException.class, () -> builder().withPipelines(null).build());
    assertThrows(NullPointerException.class, () -> builder().withRewindClipLength(null).build());
  }
}
