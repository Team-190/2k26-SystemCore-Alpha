package edu.wpi.team190.gompeilib.io.camera.coprocessor.config;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

public class CoprocessorConfigTest {
  @Test
  public void testHoldsTheName() {
    CoprocessorConfig config = CoprocessorConfig.builder().withName("limelight-front").build();
    assertEquals("limelight-front", config.name);
    assertEquals("limelight-back", config.toBuilder().withName("limelight-back").build().name);
  }

  @Test
  public void shouldRequireAName() {
    assertThrows(NullPointerException.class, () -> CoprocessorConfig.builder().build());
  }
}
