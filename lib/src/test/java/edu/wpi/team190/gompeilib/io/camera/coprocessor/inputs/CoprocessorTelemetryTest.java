package edu.wpi.team190.gompeilib.io.camera.coprocessor.inputs;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.*;

import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;

public class CoprocessorTelemetryTest {
  @Test
  public void testTelemetryRoundTripsThroughTheLog() {
    CoprocessorTelemetryAutoLogged logged = new CoprocessorTelemetryAutoLogged();
    logged.connected = true;
    logged.name = "limelight-front";
    logged.cpuTemperature = Celsius.of(65.0);
    logged.cpuUtilizationPercent = 42.0;
    logged.diskFreeMB = 1024;
    logged.upTime = Seconds.of(300.0);
    logged.acceleratorPresent = true;
    logged.acceleratorPower = Watts.of(2.5);

    LogTable table = new LogTable(0);
    logged.toLog(table);
    CoprocessorTelemetryAutoLogged replayed = new CoprocessorTelemetryAutoLogged();
    replayed.fromLog(table);

    assertTrue(replayed.connected);
    assertEquals("limelight-front", replayed.name);
    assertEquals(65.0, replayed.cpuTemperature.in(Celsius), 1e-9);
    assertEquals(42.0, replayed.cpuUtilizationPercent);
    assertEquals(1024, replayed.diskFreeMB);
    assertEquals(300.0, replayed.upTime.in(Seconds), 1e-9);
    assertTrue(replayed.acceleratorPresent);
    assertEquals(2.5, replayed.acceleratorPower.in(Watts), 1e-9);
  }
}
