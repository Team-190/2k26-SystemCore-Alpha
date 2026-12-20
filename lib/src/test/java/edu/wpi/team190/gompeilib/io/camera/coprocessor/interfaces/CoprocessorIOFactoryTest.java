package edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.io.camera.coprocessor.config.CoprocessorConfig;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.inputs.CoprocessorTelemetry;
import org.junit.jupiter.api.Test;

public class CoprocessorIOFactoryTest {
  @Test
  public void testFactoriesAreGivenTheCoprocessorsConfig() {
    CoprocessorConfig config = CoprocessorConfig.builder().withName("limelight-left").build();
    CoprocessorConfig[] received = new CoprocessorConfig[1];
    CoprocessorIOFactory factory =
        c -> {
          received[0] = c;
          return new CoprocessorIO() {};
        };

    assertNotNull(factory.create(config));
    assertSame(config, received[0]);
  }

  @Test
  public void testReplayCoprocessorsReadNothing() {
    CoprocessorIO io =
        CoprocessorIO.REPLAY_FACTORY.create(CoprocessorConfig.builder().withName("x").build());
    CoprocessorTelemetry telemetry = new CoprocessorTelemetry();
    io.updateInputs(telemetry);

    assertFalse(io.isConnected());
    assertFalse(telemetry.connected);
    assertEquals("", telemetry.name);
  }
}
