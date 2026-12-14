package edu.wpi.team190.gompeilib.io.phoenix;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

public class PhoenixFaultTest {
  @Test
  public void testExposesTheDevicesGetters() {
    FaultSignalsTest.Device device = new FaultSignalsTest.Device();
    PhoenixFault<FaultSignalsTest.Device> fault = FaultSignalsTest.TestFault.HARDWARE;

    assertSame(device.hardware, fault.live().apply(device));
    assertSame(device.stickyHardware, fault.sticky().apply(device));
    assertEquals(1L, fault.mask());
  }
}
