package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mockStatic;

import com.limelightvision.Limelight;
import com.limelightvision.PipelineConfiguration;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import org.junit.jupiter.api.Test;
import org.mockito.MockedStatic;

public class LimelightPipelinesTest {
  @Test
  public void testTypeComesFromTheFile() {
    CameraPipeline.Deployed tags =
        LimelightPipelines.fromContents(
            "tags", 0, "tags.vpr", "{\"pipeline_type\" : \"pipe_fiducial\", \"exposure\": 900}");
    assertEquals(PipelineType.FIDUCIAL, tags.type());
    assertEquals("tags", tags.name());
    assertEquals(0, tags.index());
    assertEquals("tags.vpr", tags.deployPath());

    assertEquals(
        PipelineType.OBJECT_DETECTION,
        LimelightPipelines.fromContents(
                "notes", 1, "notes.vpr", "{\"pipeline_type\":\"pipe_neuraldetector\"}")
            .type());
  }

  @Test
  public void testFileWithoutATypeIsColor() {
    assertEquals(
        PipelineType.COLOR,
        LimelightPipelines.fromContents("color", 2, "color.vpr", "{\"exposure\": 900}").type());
  }

  @Test
  public void testOversizedFileFailsAtConstruction() {
    String tooLarge =
        "{\"pipeline_type\":\"pipe_fiducial\",\"pad\":\""
            + "x".repeat(Limelight.MAX_PIPELINE_CONFIGURATION_OVERRIDE_BYTES)
            + "\"}";
    assertThrows(
        IllegalArgumentException.class,
        () -> LimelightPipelines.fromContents("big", 0, "big.vpr", tooLarge));
    assertThrows(
        IllegalArgumentException.class,
        () -> LimelightPipelines.fromContents("empty", 0, "empty.vpr", ""));
  }

  @Test
  public void testPipelineTypesMap() {
    assertEquals(PipelineType.FIDUCIAL, LimelightConversions.toPipelineType("pipe_fiducial"));
    assertEquals(
        PipelineType.OBJECT_DETECTION, LimelightConversions.toPipelineType("pipe_neuraldetector"));
    assertEquals(
        PipelineType.CLASSIFIER, LimelightConversions.toPipelineType("pipe_neuralclassifier"));
    assertEquals(PipelineType.COLOR, LimelightConversions.toPipelineType("pipe_color"));
    assertEquals(PipelineType.BARCODE, LimelightConversions.toPipelineType("pipe_barcode"));
    assertEquals(PipelineType.SCRIPT, LimelightConversions.toPipelineType("pipe_python"));
    assertEquals(PipelineType.UNKNOWN, LimelightConversions.toPipelineType("pipe_new"));
    assertEquals(PipelineType.UNKNOWN, LimelightConversions.toPipelineType(""));
    assertEquals(PipelineType.UNKNOWN, LimelightConversions.toPipelineType(null));
  }

  @Test
  public void testDeployedReadsTheFileFromTheDeployDirectory() {
    PipelineConfiguration file =
        PipelineConfiguration.fromString("{\"pipeline_type\":\"pipe_neuraldetector\"}");
    try (MockedStatic<PipelineConfiguration> configurations =
        mockStatic(PipelineConfiguration.class)) {
      configurations
          .when(() -> PipelineConfiguration.fromDeployDirectory("pipelines/notes"))
          .thenReturn(file);

      CameraPipeline.Deployed notes = LimelightPipelines.deployed("notes", 1, "pipelines/notes");

      assertEquals("notes", notes.name());
      assertEquals(1, notes.index());
      assertEquals("pipelines/notes", notes.deployPath());
      assertEquals(PipelineType.OBJECT_DETECTION, notes.type());
      assertEquals(file.getContents(), notes.contents());
    }
  }
}
