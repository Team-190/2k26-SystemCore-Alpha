package edu.wpi.team190.gompeilib.io.encoder.phoenix;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.core.CoreCANcoder;
import edu.wpi.team190.gompeilib.io.phoenix.PhoenixFault;
import java.util.function.Function;

/**
 * CTRE CANcoder fault bits, in the order Phoenix6 declares the device's fault accessors.
 *
 * <p>The bit positions are GompeiLib's own: the CANcoder implementation packs them from the
 * individual fault accessors rather than from the device's raw fault field.
 */
public enum CANcoderFault implements PhoenixFault<CoreCANcoder> {
  HARDWARE(0, CoreCANcoder::getFault_Hardware, CoreCANcoder::getStickyFault_Hardware),
  UNDERVOLTAGE(1, CoreCANcoder::getFault_Undervoltage, CoreCANcoder::getStickyFault_Undervoltage),
  BOOT_DURING_ENABLE(
      2, CoreCANcoder::getFault_BootDuringEnable, CoreCANcoder::getStickyFault_BootDuringEnable),
  UNLICENSED_FEATURE_IN_USE(
      3,
      CoreCANcoder::getFault_UnlicensedFeatureInUse,
      CoreCANcoder::getStickyFault_UnlicensedFeatureInUse),
  BAD_MAGNET(4, CoreCANcoder::getFault_BadMagnet, CoreCANcoder::getStickyFault_BadMagnet);

  private final int bit;

  private final Function<CoreCANcoder, StatusSignal<Boolean>> live;
  private final Function<CoreCANcoder, StatusSignal<Boolean>> sticky;

  CANcoderFault(
      int bit,
      Function<CoreCANcoder, StatusSignal<Boolean>> live,
      Function<CoreCANcoder, StatusSignal<Boolean>> sticky) {
    this.bit = bit;
    this.live = live;
    this.sticky = sticky;
  }

  @Override
  public Function<CoreCANcoder, StatusSignal<Boolean>> live() {
    return live;
  }

  @Override
  public Function<CoreCANcoder, StatusSignal<Boolean>> sticky() {
    return sticky;
  }

  @Override
  public int bit() {
    return bit;
  }
}
