package edu.wpi.team190.gompeilib.robot.subsystems.vision.limelight;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.robot.subsystems.vision.VisionCoprocessorConfig;
import java.util.List;
import org.junit.jupiter.api.Test;

public class VisionCoprocessorConfigLimelightTest {
  @Test
  public void testNamesTheCoprocessorAfterItsCamera() {
    VisionCoprocessorConfig config =
        VisionCoprocessorConfigLimelight.of(VisionCoprocessorHardwareLimelight4Test.CAMERA);
    assertEquals("limelight-front", config.coprocessor.name);
    assertEquals(List.of(VisionCoprocessorHardwareLimelight4Test.CAMERA), config.cameras);
  }
}
