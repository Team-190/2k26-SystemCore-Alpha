package edu.wpi.team190.gompeilib.io.camera.monocular.outputs;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.Seconds;

import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.InternalIMUMode;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation3d;

public class MonocularCameraRequestTest {
  @Test
  public void shouldRejectNullFields() {
    assertThrows(NullPointerException.class, () -> new MonocularCameraRequest.SetPipeline(null));
    assertThrows(NullPointerException.class, () -> new MonocularCameraRequest.SetIMUMode(null));
    assertThrows(NullPointerException.class, () -> new MonocularCameraRequest.SetLEDMode(null));
    assertThrows(
        NullPointerException.class, () -> new MonocularCameraRequest.SetTagDownscale(null));
    assertThrows(NullPointerException.class, () -> new MonocularCameraRequest.SetTagOffset(null));
    assertThrows(
        NullPointerException.class, () -> new MonocularCameraRequest.TriggerRewindCapture(null));
  }

  @Test
  public void testArraysAreCopiedInAndOut() {
    int[] tagIds = {4, 7};
    MonocularCameraRequest.SetTagIdFilter filter =
        new MonocularCameraRequest.SetTagIdFilter(tagIds);
    tagIds[0] = 99;
    assertArrayEquals(new int[] {4, 7}, filter.tagIds());
    filter.tagIds()[1] = 99;
    assertArrayEquals(new int[] {4, 7}, filter.tagIds());

    double[] inputs = {1.0, 2.0};
    MonocularCameraRequest.SetScriptInputs script =
        new MonocularCameraRequest.SetScriptInputs(inputs);
    inputs[0] = -1;
    script.inputs()[1] = -1;
    assertArrayEquals(new double[] {1.0, 2.0}, script.inputs());
  }

  @Test
  public void testRequestsCompareByValue() {
    CameraPipeline tags = new CameraPipeline.Stored("tags", 0, PipelineType.FIDUCIAL);
    assertEquals(
        new MonocularCameraRequest.SetPipeline(tags), new MonocularCameraRequest.SetPipeline(tags));
    assertEquals(
        new MonocularCameraRequest.SetIMUMode(InternalIMUMode.INTERNAL),
        new MonocularCameraRequest.SetIMUMode(InternalIMUMode.INTERNAL));
    assertEquals(
        new MonocularCameraRequest.TriggerRewindCapture(Seconds.of(5)),
        new MonocularCameraRequest.TriggerRewindCapture(Seconds.of(5)));
    assertEquals(
        new MonocularCameraRequest.SetTagOffset(new Translation3d(0, 0, 0.1)),
        new MonocularCameraRequest.SetTagOffset(new Translation3d(0, 0, 0.1)));
    assertNotEquals(
        new MonocularCameraRequest.SetThrottle(0), new MonocularCameraRequest.SetThrottle(190));
  }
}
