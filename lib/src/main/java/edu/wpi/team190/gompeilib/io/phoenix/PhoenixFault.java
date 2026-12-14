package edu.wpi.team190.gompeilib.io.phoenix;

import com.ctre.phoenix6.StatusSignal;
import edu.wpi.team190.gompeilib.io.base.HardwareFault;
import java.util.function.Function;

/**
 * A Phoenix6 device fault: its bit, and the device's getters for its live and sticky signals. The
 * getters are method references, so a fault Phoenix6 drops fails to compile instead of failing at
 * startup.
 *
 * @param <D> the Phoenix6 device class that declares the getters
 */
public interface PhoenixFault<D> extends HardwareFault {
  /**
   * Returns the getter for this fault's live signal.
   *
   * @return the getter
   */
  Function<D, StatusSignal<Boolean>> live();

  /**
   * Returns the getter for this fault's sticky signal.
   *
   * @return the getter
   */
  Function<D, StatusSignal<Boolean>> sticky();
}
