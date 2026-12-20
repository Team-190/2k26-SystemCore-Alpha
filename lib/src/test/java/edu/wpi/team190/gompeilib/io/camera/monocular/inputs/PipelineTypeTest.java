package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.LimelightConversions;
import org.junit.jupiter.api.Test;

public class PipelineTypeTest {
  @Test
  public void testTelemetryDefaultsToUnknown() {
    assertEquals(PipelineType.UNKNOWN, new MonocularCameraPipelineAutoLogged().pipelineType);
  }

  @Test
  public void testEveryKnownTypeIsReachableFromLimelight() {
    for (PipelineType type : PipelineType.values()) {
      String limelightName =
          switch (type) {
            case UNKNOWN -> "something new";
            case FIDUCIAL -> "pipe_fiducial";
            case OBJECT_DETECTION -> "pipe_neuraldetector";
            case CLASSIFIER -> "pipe_neuralclassifier";
            case COUNTER -> "pipe_counter";
            case OCR -> "pipe_ocr";
            case COLOR -> "pipe_color";
            case RETROREFLECTIVE -> "pipe_retro";
            case BARCODE -> "pipe_barcode";
            case SCRIPT -> "pipe_python";
            case DRIVER -> "pipe_viewfinder";
          };
      assertEquals(type, LimelightConversions.toPipelineType(limelightName), limelightName);
    }
  }
}
