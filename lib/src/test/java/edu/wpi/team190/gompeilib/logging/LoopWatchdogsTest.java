package edu.wpi.team190.gompeilib.logging;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.*;
import static org.mockito.Mockito.*;
import static org.wpilib.units.Units.Seconds;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import java.lang.reflect.Field;
import org.junit.jupiter.api.Test;
import org.mockito.MockedStatic;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.IterativeRobotBase;
import org.wpilib.framework.TimedRobot;
import org.wpilib.system.Watchdog;

public class LoopWatchdogsTest extends GompeiLibTestBase {

  private static double timeout(Class<?> owner, Object instance) throws Exception {
    Field field = owner.getDeclaredField("m_watchdog");
    field.setAccessible(true);
    return ((Watchdog) field.get(instance)).getTimeout();
  }

  @Test
  public void testRaisesBothWatchdogTimeouts() throws Exception {
    TimedRobot robot = new TimedRobot() {};
    try {
      LoopWatchdogs.silence(robot);

      assertEquals(LoopWatchdogs.NEVER.in(Seconds), timeout(IterativeRobotBase.class, robot));
      assertEquals(
          LoopWatchdogs.NEVER.in(Seconds),
          timeout(CommandScheduler.class, CommandScheduler.getInstance()));
    } finally {
      robot.close();
      CommandScheduler.getInstance().setPeriod(TimedRobot.DEFAULT_PERIOD);
    }
  }

  @Test
  public void testWarnsAndStillSilencesTheSchedulerIfTheRobotFieldIsMissing() throws Exception {
    TimedRobot robot = new TimedRobot() {};
    try (MockedStatic<DriverStationErrors> errors = mockStatic(DriverStationErrors.class)) {
      LoopWatchdogs.silence(robot, "noSuchField");

      errors.verify(
          () ->
              DriverStationErrors.reportWarning(
                  contains("Could not silence the robot loop watchdog"), eq(false)));
      assertEquals(
          LoopWatchdogs.NEVER.in(Seconds),
          timeout(CommandScheduler.class, CommandScheduler.getInstance()));
      assertNotEquals(LoopWatchdogs.NEVER.in(Seconds), timeout(IterativeRobotBase.class, robot));
    } finally {
      robot.close();
      CommandScheduler.getInstance().setPeriod(TimedRobot.DEFAULT_PERIOD);
    }
  }
}
