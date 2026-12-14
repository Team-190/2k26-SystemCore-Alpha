package edu.wpi.team190.gompeilib.io.gyro.phoenix;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.core.CorePigeon2;
import edu.wpi.team190.gompeilib.io.phoenix.PhoenixFault;
import java.util.function.Function;

/**
 * CTRE Pigeon2 fault bits, in the order Phoenix6 declares the device's fault accessors.
 *
 * <p>The bit positions are GompeiLib's own: the Pigeon2 implementation packs them from the
 * individual fault accessors rather than from the device's raw fault field.
 */
public enum Pigeon2Fault implements PhoenixFault<CorePigeon2> {
  HARDWARE(0, CorePigeon2::getFault_Hardware, CorePigeon2::getStickyFault_Hardware),
  UNDERVOLTAGE(1, CorePigeon2::getFault_Undervoltage, CorePigeon2::getStickyFault_Undervoltage),
  BOOT_DURING_ENABLE(
      2, CorePigeon2::getFault_BootDuringEnable, CorePigeon2::getStickyFault_BootDuringEnable),
  UNLICENSED_FEATURE_IN_USE(
      3,
      CorePigeon2::getFault_UnlicensedFeatureInUse,
      CorePigeon2::getStickyFault_UnlicensedFeatureInUse),
  BOOTUP_ACCELEROMETER(
      4,
      CorePigeon2::getFault_BootupAccelerometer,
      CorePigeon2::getStickyFault_BootupAccelerometer),
  BOOTUP_GYROSCOPE(
      5, CorePigeon2::getFault_BootupGyroscope, CorePigeon2::getStickyFault_BootupGyroscope),
  BOOTUP_MAGNETOMETER(
      6, CorePigeon2::getFault_BootupMagnetometer, CorePigeon2::getStickyFault_BootupMagnetometer),
  BOOT_INTO_MOTION(
      7, CorePigeon2::getFault_BootIntoMotion, CorePigeon2::getStickyFault_BootIntoMotion),
  DATA_ACQUIRED_LATE(
      8, CorePigeon2::getFault_DataAcquiredLate, CorePigeon2::getStickyFault_DataAcquiredLate),
  LOOP_TIME_SLOW(9, CorePigeon2::getFault_LoopTimeSlow, CorePigeon2::getStickyFault_LoopTimeSlow),
  SATURATED_MAGNETOMETER(
      10,
      CorePigeon2::getFault_SaturatedMagnetometer,
      CorePigeon2::getStickyFault_SaturatedMagnetometer),
  SATURATED_ACCELEROMETER(
      11,
      CorePigeon2::getFault_SaturatedAccelerometer,
      CorePigeon2::getStickyFault_SaturatedAccelerometer),
  SATURATED_GYROSCOPE(
      12, CorePigeon2::getFault_SaturatedGyroscope, CorePigeon2::getStickyFault_SaturatedGyroscope);

  private final int bit;

  private final Function<CorePigeon2, StatusSignal<Boolean>> live;
  private final Function<CorePigeon2, StatusSignal<Boolean>> sticky;

  Pigeon2Fault(
      int bit,
      Function<CorePigeon2, StatusSignal<Boolean>> live,
      Function<CorePigeon2, StatusSignal<Boolean>> sticky) {
    this.bit = bit;
    this.live = live;
    this.sticky = sticky;
  }

  @Override
  public Function<CorePigeon2, StatusSignal<Boolean>> live() {
    return live;
  }

  @Override
  public Function<CorePigeon2, StatusSignal<Boolean>> sticky() {
    return sticky;
  }

  @Override
  public int bit() {
    return bit;
  }
}
