package edu.wpi.team190.gompeilib.io.phoenix;

import com.ctre.phoenix6.StatusSignal;
import edu.wpi.team190.gompeilib.io.base.HardwareFault;
import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.function.UnaryOperator;

/**
 * A Phoenix6 device's individual live and sticky fault signals, packed into {@link HardwareFault}
 * bit fields. Packing from the per-fault getters avoids depending on the device's raw fault-field
 * layout. Each fault names its own getters ({@link PhoenixFault}), so no reflection is needed.
 *
 * @param <F> the device's fault enum
 */
public final class FaultSignals<F extends Enum<F> & HardwareFault> {
  // Plain arrays, indexed alike: iterating a map every cycle allocates.
  private final long[] masks;
  private final StatusSignal<Boolean>[] live;
  private final StatusSignal<Boolean>[] sticky;
  private long packedLive = 0L;
  private long packedSticky = 0L;

  @SuppressWarnings("unchecked") // Arrays of a generic type
  private FaultSignals(
      List<F> faults, List<StatusSignal<Boolean>> live, List<StatusSignal<Boolean>> sticky) {
    masks = new long[faults.size()];
    for (int i = 0; i < masks.length; i++) {
      masks[i] = faults.get(i).mask();
    }
    this.live = live.toArray(StatusSignal[]::new);
    this.sticky = sticky.toArray(StatusSignal[]::new);
  }

  /**
   * Reads every fault's live and sticky signal from a device.
   *
   * @param device the Phoenix6 device
   * @param type the device's fault enum
   * @param trackLive called with each live fault signal, returning the signal to keep
   * @param trackSticky called with each sticky fault signal, returning the signal to keep
   * @param <D> the device class that declares the fault getters
   * @param <F> the device's fault enum
   * @return the fault signals
   */
  public static <D, F extends Enum<F> & PhoenixFault<D>> FaultSignals<F> of(
      D device,
      Class<F> type,
      UnaryOperator<StatusSignal<Boolean>> trackLive,
      UnaryOperator<StatusSignal<Boolean>> trackSticky) {
    List<F> faults = List.copyOf(EnumSet.allOf(type));
    List<StatusSignal<Boolean>> live = new ArrayList<>(faults.size());
    List<StatusSignal<Boolean>> sticky = new ArrayList<>(faults.size());
    for (F fault : faults) {
      live.add(trackLive.apply(fault.live().apply(device)));
      sticky.add(trackSticky.apply(fault.sticky().apply(device)));
    }
    return new FaultSignals<>(faults, live, sticky);
  }

  /**
   * Re-packs the live and sticky faults if any of their signals has new data since the last call.
   * Fault signals publish slowly, so most cycles have nothing new and skip reading every signal.
   *
   * @return whether any fault signal had new data
   */
  public boolean update() {
    boolean updated = false;
    if (anyUpdated(live)) {
      packedLive = pack(live);
      updated = true;
    }
    if (anyUpdated(sticky)) {
      packedSticky = pack(sticky);
      updated = true;
    }
    return updated;
  }

  /**
   * Returns the live faults as of the last {@link #update()}, packed.
   *
   * @return the live fault bits
   */
  public long faults() {
    return packedLive;
  }

  /**
   * Returns the sticky faults as of the last {@link #update()}, packed.
   *
   * @return the sticky fault bits
   */
  public long stickyFaults() {
    return packedSticky;
  }

  private static boolean anyUpdated(StatusSignal<Boolean>[] signals) {
    boolean updated = false;
    for (StatusSignal<Boolean> signal : signals) {
      // Check every signal: hasUpdated() also marks it as seen.
      updated |= signal.hasUpdated();
    }
    return updated;
  }

  private long pack(StatusSignal<Boolean>[] signals) {
    long packed = 0L;
    for (int i = 0; i < signals.length; i++) {
      if (Boolean.TRUE.equals(signals[i].getValue())) {
        packed |= masks[i];
      }
    }
    return packed;
  }
}
