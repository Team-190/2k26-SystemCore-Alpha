package edu.wpi.team190.gompeilib.io.gamepad;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import java.lang.reflect.Method;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.button.Trigger;
import org.wpilib.simulation.DriverStationSim;

public class XKeysInputTest extends GompeiLibTestBase {
  private static final int PORT = 3;

  @BeforeEach
  public void setUp() {
    DriverStationSim.resetData();
    DriverStationSim.setJoystickButtonsMaximumIndex(PORT, 32);
    DriverStationSim.setJoystickButtonsAvailable(PORT, 0xFFFFFFFFL);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  public void tearDown() {
    CommandScheduler.getInstance().getDefaultButtonLoop().clear();
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
  }

  private static void press(int... buttons) {
    for (int button = 0; button < 32; button++) {
      DriverStationSim.setJoystickButton(PORT, button, false);
    }
    for (int button : buttons) {
      DriverStationSim.setJoystickButton(PORT, button, true);
    }
    DriverStationSim.notifyNewData();
  }

  @Test
  public void testEachKeyNeedsItsRowAndItsColumn() throws ReflectiveOperationException {
    XKeysInput xkeys = new XKeysInput(PORT);
    for (XKeysInput.Rows row : XKeysInput.Rows.values()) {
      for (XKeysInput.Cols col : XKeysInput.Cols.values()) {
        String key = row.name().substring(1) + col.name().substring(1);
        Method method = XKeysInput.class.getMethod(key);
        Trigger trigger = (Trigger) method.invoke(xkeys);

        press(row.value, col.value);
        assertTrue(trigger.getAsBoolean(), key + " with its row and column");
        press(row.value);
        assertFalse(trigger.getAsBoolean(), key + " with only its row");
        press(col.value);
        assertFalse(trigger.getAsBoolean(), key + " with only its column");
      }
    }
  }

  @Test
  public void testRowAndColumnButtons() {
    assertEquals(8, XKeysInput.Rows.values().length);
    assertEquals(11, XKeysInput.Rows.ka.value);
    assertEquals(18, XKeysInput.Rows.kh.value);
    assertEquals(10, XKeysInput.Cols.values().length);
    assertEquals(1, XKeysInput.Cols.k1.value);
    assertEquals(10, XKeysInput.Cols.k10.value);
  }
}
