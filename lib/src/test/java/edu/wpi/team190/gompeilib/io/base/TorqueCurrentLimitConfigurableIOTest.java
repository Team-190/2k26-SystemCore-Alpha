package edu.wpi.team190.gompeilib.io.base;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;

import edu.wpi.team190.gompeilib.io.motor.config.TorqueCurrentLimits;
import org.junit.jupiter.api.Test;

public class TorqueCurrentLimitConfigurableIOTest {

  @Test
  public void testDefaultMethods() {
    TorqueCurrentLimitConfigurableIO io = new TorqueCurrentLimitConfigurableIO() {};

    assertDoesNotThrow(() -> io.updateTorqueCurrentLimits(TorqueCurrentLimits.NONE));
  }
}
