package edu.wpi.team190.gompeilib.io.camera.coprocessor.limelight;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;
import static org.wpilib.units.Units.*;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.inputs.CoprocessorTelemetry;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.msgpack.jackson.dataformat.MessagePackFactory;

public class CoprocessorIOLimelightTest {
  /** A frame carrying the hardware block the coprocessor half reads */
  private static LimelightResults hardwareFrame() throws Exception {
    Map<String, Object> frame =
        Map.of(
            "v",
            1,
            "ntconnected",
            1,
            "hw",
            Map.of(
                "temp",
                61.0,
                "cpu",
                37.0,
                "ram",
                22.0,
                "dfree",
                2048,
                "dtot",
                8192,
                "hailo",
                Map.of("present", 1, "type", "hailo8", "temp", 55.0, "power", 2.5, "throttle", 0)));
    byte[] bytes = new ObjectMapper(new MessagePackFactory()).writeValueAsBytes(frame);
    return Limelight.decode(bytes, 12_340_000_000L);
  }

  @Test
  public void testFillsHardware() throws Exception {
    Limelight limelight = mock(Limelight.class);
    when(limelight.getLatestResults()).thenReturn(hardwareFrame());
    when(limelight.isConnected()).thenReturn(true);
    when(limelight.getName()).thenReturn("limelight-front");
    when(limelight.getProtocolVersion()).thenReturn(7);

    CoprocessorIOLimelight io = new CoprocessorIOLimelight(limelight);
    CoprocessorTelemetry telemetry = new CoprocessorTelemetry();
    io.updateInputs(telemetry);

    assertTrue(telemetry.connected);
    assertTrue(telemetry.networkTablesConnected);
    assertEquals("limelight-front", telemetry.name);
    assertEquals(7, telemetry.protocolVersion);
    assertEquals(61.0, telemetry.cpuTemperature.in(Celsius), 1e-9);
    assertEquals(37.0, telemetry.cpuUtilizationPercent);
    assertEquals(22.0, telemetry.memoryUtilizationPercent);
    assertEquals(2048, telemetry.diskFreeMB);
    assertEquals(8192, telemetry.diskTotalMB);
    assertEquals(75.0, telemetry.diskUtilizationPercent, 1e-9);
    assertTrue(telemetry.acceleratorPresent);
    assertEquals("hailo8", telemetry.acceleratorType);
    assertEquals(2.5, telemetry.acceleratorPower.in(Watts), 1e-9);
    assertEquals(55.0, telemetry.acceleratorTemperature.in(Celsius), 1e-9);
    assertFalse(telemetry.acceleratorThrottling);
  }

  @Test
  public void testUnreportedDiskIsNotDividedByZero() {
    Limelight limelight = mock(Limelight.class);
    when(limelight.getLatestResults()).thenReturn(new LimelightResults());
    CoprocessorTelemetry telemetry = new CoprocessorTelemetry();
    new CoprocessorIOLimelight(limelight).updateInputs(telemetry);
    assertEquals(0.0, telemetry.diskUtilizationPercent);
  }

  @Test
  public void testConfigNamesTheLimelight() {
    CoprocessorIOLimelight io =
        new CoprocessorIOLimelight(
            edu.wpi.team190.gompeilib.io.camera.coprocessor.config.CoprocessorConfig.builder()
                .withName("limelight-coverage")
                .build());
    assertFalse(io.isConnected(), "nothing is publishing under that name");
  }
}
