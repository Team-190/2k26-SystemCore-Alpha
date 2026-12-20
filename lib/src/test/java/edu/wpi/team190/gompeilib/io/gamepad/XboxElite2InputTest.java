package edu.wpi.team190.gompeilib.io.gamepad;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import java.util.Map;
import java.util.function.Function;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.event.EventLoop;
import org.wpilib.simulation.DriverStationSim;

public class XboxElite2InputTest extends GompeiLibTestBase {
  private static final int PORT = 2;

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

  private static void press(int button, boolean pressed) {
    DriverStationSim.setJoystickButton(PORT, button, pressed);
    DriverStationSim.notifyNewData();
  }

  @Test
  public void testPaddlesAreTheirMappedButtons() {
    XboxElite2Input controller = new XboxElite2Input(PORT);
    EventLoop loop = new EventLoop();
    Map<Gamepad.Button, Function<XboxElite2Input, Trigger[]>> paddles =
        Map.of(
            Gamepad.Button.BACK,
            c -> new Trigger[] {c.topLeftPaddle(), c.topLeftPaddle(loop)},
            Gamepad.Button.START,
            c -> new Trigger[] {c.topRightPaddle(), c.topRightPaddle(loop)},
            Gamepad.Button.LEFT_STICK,
            c -> new Trigger[] {c.bottomLeftPaddle(), c.bottomLeftPaddle(loop)},
            Gamepad.Button.RIGHT_STICK,
            c -> new Trigger[] {c.bottomRightPaddle(), c.bottomRightPaddle(loop)});

    for (Map.Entry<Gamepad.Button, Function<XboxElite2Input, Trigger[]>> paddle :
        paddles.entrySet()) {
      for (Trigger trigger : paddle.getValue().apply(controller)) {
        press(paddle.getKey().value, true);
        assertTrue(trigger.getAsBoolean(), paddle.getKey() + " pressed");
        press(paddle.getKey().value, false);
        assertFalse(trigger.getAsBoolean(), paddle.getKey() + " released");
      }
    }
  }
}
