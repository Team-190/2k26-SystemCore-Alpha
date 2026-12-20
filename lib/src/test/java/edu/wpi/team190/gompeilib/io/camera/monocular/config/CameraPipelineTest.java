package edu.wpi.team190.gompeilib.io.camera.monocular.config;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import org.junit.jupiter.api.Test;

public class CameraPipelineTest {
  @Test
  public void testBothKindsNameTheirSlotAndType() {
    CameraPipeline stored = new CameraPipeline.Stored("tags", 0, PipelineType.FIDUCIAL);
    CameraPipeline deployed =
        new CameraPipeline.Deployed("notes", 1, PipelineType.OBJECT_DETECTION, "notes.vpr", "{}");
    assertEquals("tags", stored.name());
    assertEquals(0, stored.index());
    assertEquals(PipelineType.FIDUCIAL, stored.type());
    assertEquals("notes", deployed.name());
    assertEquals(1, deployed.index());
    assertEquals(PipelineType.OBJECT_DETECTION, deployed.type());
  }

  @Test
  public void shouldRejectNegativeIndices() {
    assertThrows(
        IllegalArgumentException.class,
        () -> new CameraPipeline.Stored("tags", -1, PipelineType.FIDUCIAL));
    assertThrows(
        IllegalArgumentException.class,
        () -> new CameraPipeline.Deployed("notes", -1, PipelineType.FIDUCIAL, "a.vpr", "{}"));
  }

  @Test
  public void shouldRejectNullFields() {
    assertThrows(
        NullPointerException.class,
        () -> new CameraPipeline.Stored(null, 0, PipelineType.FIDUCIAL));
    assertThrows(NullPointerException.class, () -> new CameraPipeline.Stored("tags", 0, null));
    assertThrows(
        NullPointerException.class,
        () -> new CameraPipeline.Deployed("notes", 0, PipelineType.FIDUCIAL, null, "{}"));
    assertThrows(
        NullPointerException.class,
        () -> new CameraPipeline.Deployed("notes", 0, PipelineType.FIDUCIAL, "a.vpr", null));
  }
}
