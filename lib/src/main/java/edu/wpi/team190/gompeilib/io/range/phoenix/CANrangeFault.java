package edu.wpi.team190.gompeilib.io.range.phoenix;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.core.CoreCANrange;
import edu.wpi.team190.gompeilib.io.phoenix.PhoenixFault;
import java.util.function.Function;

/**
 * CTRE CANrange fault bits, in the order Phoenix6 declares the device's fault accessors.
 *
 * <p>The bit positions are GompeiLib's own: the CANrange implementation packs them from the
 * individual fault accessors rather than from the device's raw fault field.
 */
public enum CANrangeFault implements PhoenixFault<CoreCANrange> {
  HARDWARE(0, CoreCANrange::getFault_Hardware, CoreCANrange::getStickyFault_Hardware),
  UNDERVOLTAGE(1, CoreCANrange::getFault_Undervoltage, CoreCANrange::getStickyFault_Undervoltage),
  BOOT_DURING_ENABLE(
      2, CoreCANrange::getFault_BootDuringEnable, CoreCANrange::getStickyFault_BootDuringEnable),
  UNLICENSED_FEATURE_IN_USE(
      3,
      CoreCANrange::getFault_UnlicensedFeatureInUse,
      CoreCANrange::getStickyFault_UnlicensedFeatureInUse);

  private final int bit;

  private final Function<CoreCANrange, StatusSignal<Boolean>> live;
  private final Function<CoreCANrange, StatusSignal<Boolean>> sticky;

  CANrangeFault(
      int bit,
      Function<CoreCANrange, StatusSignal<Boolean>> live,
      Function<CoreCANrange, StatusSignal<Boolean>> sticky) {
    this.bit = bit;
    this.live = live;
    this.sticky = sticky;
  }

  @Override
  public Function<CoreCANrange, StatusSignal<Boolean>> live() {
    return live;
  }

  @Override
  public Function<CoreCANrange, StatusSignal<Boolean>> sticky() {
    return sticky;
  }

  @Override
  public int bit() {
    return bit;
  }
}
