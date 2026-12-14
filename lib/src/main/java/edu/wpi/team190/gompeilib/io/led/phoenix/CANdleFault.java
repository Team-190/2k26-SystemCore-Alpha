package edu.wpi.team190.gompeilib.io.led.phoenix;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.core.CoreCANdle;
import edu.wpi.team190.gompeilib.io.phoenix.PhoenixFault;
import java.util.function.Function;

/**
 * CTRE CANdle fault bits, in the order Phoenix6 declares the device's fault accessors.
 *
 * <p>The bit positions are GompeiLib's own: the CANdle implementation packs them from the
 * individual fault accessors rather than from the device's raw fault field.
 */
public enum CANdleFault implements PhoenixFault<CoreCANdle> {
  HARDWARE(0, CoreCANdle::getFault_Hardware, CoreCANdle::getStickyFault_Hardware),
  UNDERVOLTAGE(1, CoreCANdle::getFault_Undervoltage, CoreCANdle::getStickyFault_Undervoltage),
  BOOT_DURING_ENABLE(
      2, CoreCANdle::getFault_BootDuringEnable, CoreCANdle::getStickyFault_BootDuringEnable),
  UNLICENSED_FEATURE_IN_USE(
      3,
      CoreCANdle::getFault_UnlicensedFeatureInUse,
      CoreCANdle::getStickyFault_UnlicensedFeatureInUse),
  OVERVOLTAGE(4, CoreCANdle::getFault_Overvoltage, CoreCANdle::getStickyFault_Overvoltage),
  THERMAL(5, CoreCANdle::getFault_Thermal, CoreCANdle::getStickyFault_Thermal),
  SOFTWARE_FUSE(6, CoreCANdle::getFault_SoftwareFuse, CoreCANdle::getStickyFault_SoftwareFuse),
  SHORT_CIRCUIT(7, CoreCANdle::getFault_ShortCircuit, CoreCANdle::getStickyFault_ShortCircuit),
  FIVE_V_TOO_HIGH(8, CoreCANdle::getFault_5VTooHigh, CoreCANdle::getStickyFault_5VTooHigh),
  FIVE_V_TOO_LOW(9, CoreCANdle::getFault_5VTooLow, CoreCANdle::getStickyFault_5VTooLow);

  private final int bit;

  private final Function<CoreCANdle, StatusSignal<Boolean>> live;
  private final Function<CoreCANdle, StatusSignal<Boolean>> sticky;

  CANdleFault(
      int bit,
      Function<CoreCANdle, StatusSignal<Boolean>> live,
      Function<CoreCANdle, StatusSignal<Boolean>> sticky) {
    this.bit = bit;
    this.live = live;
    this.sticky = sticky;
  }

  @Override
  public Function<CoreCANdle, StatusSignal<Boolean>> live() {
    return live;
  }

  @Override
  public Function<CoreCANdle, StatusSignal<Boolean>> sticky() {
    return sticky;
  }

  @Override
  public int bit() {
    return bit;
  }
}
