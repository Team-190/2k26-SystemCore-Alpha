package edu.wpi.team190.gompeilib.io.phoenix;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.ParentDevice;
import edu.wpi.team190.gompeilib.io.base.Signal;
import edu.wpi.team190.gompeilib.io.base.SignalGroup;
import edu.wpi.team190.gompeilib.io.base.SignalRates;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.littletonrobotics.junction.Logger;
import org.wpilib.units.measure.Frequency;

/**
 * Collects a Phoenix6 device's status signals, each tagged with the {@link Signal} it fills, then
 * sets every signal's update rate, trims unused frames, and registers the signals on the device's
 * bus for synchronized refresh at their rate. The signals that are off are logged once, under
 * {@code SkippedSignals/<bus>/<type><id>}.
 *
 * @param <S> the device's signal enum
 * @param <G> the device's group enum
 */
public final class SignalTracker<S extends Enum<S> & Signal<G>, G extends Enum<G> & SignalGroup> {
  private final SignalRates<S, G> rates;
  private final Map<Frequency, List<BaseStatusSignal>> signalsByRate = new LinkedHashMap<>();

  /**
   * Creates a tracker.
   *
   * @param rates the device's configured rates
   */
  public SignalTracker(SignalRates<S, G> rates) {
    this.rates = rates;
  }

  /**
   * Tracks a status signal at its {@link Signal}'s rate. A signal whose rate is zero is turned off
   * and left out of the synchronized refresh, so it holds its last value.
   *
   * @param signal which signal this is
   * @param status the status signal
   * @param <T> the signal's value type
   * @return {@code status}
   */
  public <T> StatusSignal<T> track(S signal, StatusSignal<T> status) {
    signalsByRate.computeIfAbsent(rates.rateFor(signal), rate -> new ArrayList<>()).add(status);
    return status;
  }

  /**
   * Tracks every live and sticky fault signal on a device.
   *
   * @param device the device
   * @param type the device's fault enum
   * @param live the signal the live faults fill
   * @param sticky the signal the sticky faults fill
   * @param <D> the device class that declares the fault getters
   * @param <F> the device's fault enum
   * @return the fault signals
   */
  public <D, F extends Enum<F> & PhoenixFault<D>> FaultSignals<F> trackFaults(
      D device, Class<F> type, S live, S sticky) {
    return FaultSignals.of(
        device, type, status -> track(live, status), status -> track(sticky, status));
  }

  /**
   * Applies every tracked signal's rate, disables the device's unused frames, and registers the
   * signals for synchronized refresh on {@code bus}.
   *
   * @param device the device
   * @param bus the device's bus
   */
  public void apply(ParentDevice device, CANBus bus) {
    for (Map.Entry<Frequency, List<BaseStatusSignal>> rate : signalsByRate.entrySet()) {
      BaseStatusSignal.setUpdateFrequencyForAll(
          rate.getKey(), rate.getValue().toArray(BaseStatusSignal[]::new));
    }
    device.optimizeBusUtilization();
    for (Map.Entry<Frequency, List<BaseStatusSignal>> rate : signalsByRate.entrySet()) {
      if (rate.getKey().gt(SignalRates.OFF)) {
        PhoenixUtil.registerSignals(
            bus, rate.getKey(), rate.getValue().toArray(BaseStatusSignal[]::new));
      }
    }
    Logger.recordOutput(skippedSignalsKey(device, bus), skippedSignalNames());
  }

  /**
   * Returns where a device's skipped signals are logged: {@code SkippedSignals/<bus>/<type><id>}.
   *
   * @param device the device
   * @param bus the device's bus
   * @return the log key
   */
  static String skippedSignalsKey(ParentDevice device, CANBus bus) {
    return "SkippedSignals/"
        + bus.getName()
        + "/"
        + device.getClass().getSimpleName()
        + device.getDeviceID();
  }

  /**
   * Returns the names of every signal that is off, so it is never refreshed, read, or logged.
   *
   * @return the names, in declaration order
   */
  String[] skippedSignalNames() {
    return rates.skippedSignals().stream().map(Enum::name).toArray(String[]::new);
  }
}
