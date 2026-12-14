package edu.wpi.team190.gompeilib.logging;

import static org.wpilib.units.Units.Seconds;

import java.lang.reflect.Field;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.IterativeRobotBase;
import org.wpilib.system.Watchdog;
import org.wpilib.units.measure.Time;

/**
 * Silences WPILib's loop-overrun watchdogs.
 *
 * <p>When a cycle runs long, {@link IterativeRobotBase} and {@link CommandScheduler} each print an
 * overrun warning and a per-epoch breakdown. Building and printing those (and the warning's stack
 * capture) runs on the main thread inside the late cycle, so an overrun makes the next one more
 * likely. Loop timing is already logged by AdvantageKit ({@code LoggedRobot/FullCycleMS}) and the
 * {@link Trace} profiler, so the prints add cost without adding information.
 *
 * <p>The epochs are still recorded every cycle; only the timeouts are raised so the watchdogs never
 * expire.
 */
public final class LoopWatchdogs {
  /** Long enough that no watchdog expires during a match or a day of practice. */
  static final Time NEVER = Seconds.of(1.0e6);

  /** The robot's private watchdog; WPILib exposes no setter for its timeout. */
  static final String ROBOT_WATCHDOG_FIELD = "m_watchdog";

  private LoopWatchdogs() {}

  /**
   * Stops the robot's and the command scheduler's watchdogs from printing overrun warnings. Call
   * once, from the robot's constructor.
   *
   * @param robot the robot
   */
  public static void silence(IterativeRobotBase robot) {
    silence(robot, ROBOT_WATCHDOG_FIELD);
  }

  /**
   * Silences both watchdogs, reading the robot's from {@code fieldName}. If WPILib renames that
   * field, only the scheduler's watchdog is silenced and a warning says so.
   */
  static void silence(IterativeRobotBase robot, String fieldName) {
    CommandScheduler.getInstance().setPeriod(NEVER.in(Seconds));
    try {
      Field field = IterativeRobotBase.class.getDeclaredField(fieldName);
      field.setAccessible(true);
      ((Watchdog) field.get(robot)).setTimeout(NEVER.in(Seconds));
    } catch (ReflectiveOperationException e) {
      DriverStationErrors.reportWarning(
          "[GompeiLib] Could not silence the robot loop watchdog: " + e, false);
    }
  }
}
