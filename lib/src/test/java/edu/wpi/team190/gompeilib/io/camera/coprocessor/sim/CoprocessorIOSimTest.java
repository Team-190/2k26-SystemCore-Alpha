package edu.wpi.team190.gompeilib.io.camera.coprocessor.sim;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.io.camera.coprocessor.config.CoprocessorConfig;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.inputs.CoprocessorTelemetry;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces.CoprocessorIO;
import org.junit.jupiter.api.Test;

public class CoprocessorIOSimTest {
  @Test
  public void testIsConnectedUnderItsName() {
    CoprocessorIO io =
        CoprocessorIOSim.FACTORY.create(CoprocessorConfig.builder().withName("sim-front").build());
    CoprocessorTelemetry telemetry = new CoprocessorTelemetry();
    io.updateInputs(telemetry);

    assertTrue(io.isConnected());
    assertTrue(telemetry.connected);
    assertTrue(telemetry.networkTablesConnected);
    assertEquals("sim-front", telemetry.name);
  }
}
