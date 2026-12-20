package edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.io.camera.coprocessor.inputs.CoprocessorTelemetry;
import org.junit.jupiter.api.Test;

public class CoprocessorIOTest {
  @Test
  public void testDefaultIOLeavesTelemetryAtItsDefaults() {
    CoprocessorIO io = new CoprocessorIO() {};
    CoprocessorTelemetry telemetry = new CoprocessorTelemetry();
    CoprocessorTelemetry untouched = new CoprocessorTelemetry();

    io.updateInputs(telemetry);

    assertEquals(untouched.connected, telemetry.connected);
    assertEquals(untouched.name, telemetry.name);
    assertEquals(untouched.cpuUtilizationPercent, telemetry.cpuUtilizationPercent);
  }
}
