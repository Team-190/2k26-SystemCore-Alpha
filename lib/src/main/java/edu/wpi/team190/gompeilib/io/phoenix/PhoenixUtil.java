package edu.wpi.team190.gompeilib.io.phoenix;

import static org.wpilib.units.Units.Hertz;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import edu.wpi.team190.gompeilib.GompeiLib;
import edu.wpi.team190.gompeilib.logging.Trace;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
import org.wpilib.units.measure.Frequency;

public class PhoenixUtil {
  /** Attempts to run the command until no error is produced. */
  public static void tryUntilOk(int maxAttempts, Supplier<StatusCode> command) {
    for (int i = 0; i < maxAttempts; i++) {
      var error = command.get();
      if (error.isOK()) break;
    }
  }

  /**
   * A set of signals refreshed together: one CAN bus, one publish rate. {@link
   * BaseStatusSignal#refreshAll} requires every signal in a call to share a bus.
   */
  private static final class RefreshGroup {
    private final CANBus bus;
    private final Frequency rate;
    private final int phase;
    private BaseStatusSignal[] signals = new BaseStatusSignal[0];

    private RefreshGroup(CANBus bus, Frequency rate, int phase) {
      this.bus = bus;
      this.rate = rate;
      this.phase = phase;
    }

    private void add(BaseStatusSignal... added) {
      BaseStatusSignal[] merged = new BaseStatusSignal[signals.length + added.length];
      System.arraycopy(signals, 0, merged, 0, signals.length);
      System.arraycopy(added, 0, merged, signals.length, added.length);
      signals = merged;
    }
  }

  /** Refresh at least this many times per publish period, so a refresh adds little staleness. */
  private static final double REFRESHES_PER_PUBLISH = 2.0;

  /** The rate of signals registered without one: refreshed every loop cycle. */
  public static final Frequency EVERY_CYCLE = Hertz.of(Double.POSITIVE_INFINITY);

  private static final List<RefreshGroup> groups = new ArrayList<>();
  private static long cycle = 0;

  /**
   * Registers signals to refresh every loop cycle, whatever their publish rate.
   *
   * @param canBus the bus the signals live on
   * @param signals the signals
   */
  public static void registerSignals(CANBus canBus, BaseStatusSignal... signals) {
    registerSignals(canBus, EVERY_CYCLE, signals);
  }

  /**
   * Registers signals published at {@code rate} for synchronized refresh. Signals are grouped per
   * CAN bus and rate. Each group is refreshed about {@value #REFRESHES_PER_PUBLISH} times per
   * publish period instead of every loop cycle, and never more often than the loop runs. A slow
   * signal (faults, temperatures) then costs nothing on most cycles. This supports any number of
   * SystemCore CAN ports and CANivores.
   *
   * @param canBus the bus the signals live on
   * @param rate the rate the signals are published at
   * @param signals the signals
   */
  public static void registerSignals(CANBus canBus, Frequency rate, BaseStatusSignal... signals) {
    if (signals.length == 0) {
      return;
    }
    for (RefreshGroup group : groups) {
      if (group.bus.equals(canBus) && group.rate.isEquivalent(rate)) {
        group.add(signals);
        return;
      }
    }
    // Each new group starts on a different cycle, so slow groups do not all land on one cycle.
    RefreshGroup group = new RefreshGroup(canBus, rate, groups.size());
    group.add(signals);
    groups.add(group);
  }

  /** Refreshes every signal group that is due this cycle, one synchronized refresh per group. */
  @Trace
  public static void refreshAll() {
    Frequency loopRate = Seconds.of(GompeiLib.getLoopPeriod()).asFrequency();
    for (RefreshGroup group : groups) {
      long divisor = refreshDivisor(loopRate, group.rate);
      if ((cycle + group.phase) % divisor == 0) {
        BaseStatusSignal.refreshAll(group.signals);
      }
    }
    cycle++;
  }

  /**
   * Returns how many loop cycles apart a group published at {@code rate} is refreshed.
   *
   * @param loopRate the main loop rate
   * @param rate the group's publish rate
   * @return the number of cycles between refreshes, at least 1
   */
  static long refreshDivisor(Frequency loopRate, Frequency rate) {
    Frequency refreshRate = rate.times(REFRESHES_PER_PUBLISH);
    return Math.max(1L, (long) Math.floor(loopRate.in(Hertz) / refreshRate.in(Hertz)));
  }
}
