package edu.wpi.team190.gompeilib.io.motor.phoenix;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.core.CoreTalonFX;
import edu.wpi.team190.gompeilib.io.phoenix.PhoenixFault;
import java.util.function.Function;

/**
 * CTRE TalonFX fault bits, in the order Phoenix6 declares the device's fault accessors.
 *
 * <p>The bit positions are GompeiLib's own: the TalonFX implementation packs them from the
 * individual fault accessors rather than from the device's raw fault field.
 */
public enum TalonFXFault implements PhoenixFault<CoreTalonFX> {
  HARDWARE(0, CoreTalonFX::getFault_Hardware, CoreTalonFX::getStickyFault_Hardware),
  PROC_TEMP(1, CoreTalonFX::getFault_ProcTemp, CoreTalonFX::getStickyFault_ProcTemp),
  DEVICE_TEMP(2, CoreTalonFX::getFault_DeviceTemp, CoreTalonFX::getStickyFault_DeviceTemp),
  UNDERVOLTAGE(3, CoreTalonFX::getFault_Undervoltage, CoreTalonFX::getStickyFault_Undervoltage),
  BOOT_DURING_ENABLE(
      4, CoreTalonFX::getFault_BootDuringEnable, CoreTalonFX::getStickyFault_BootDuringEnable),
  UNLICENSED_FEATURE_IN_USE(
      5,
      CoreTalonFX::getFault_UnlicensedFeatureInUse,
      CoreTalonFX::getStickyFault_UnlicensedFeatureInUse),
  BRIDGE_BROWNOUT(
      6, CoreTalonFX::getFault_BridgeBrownout, CoreTalonFX::getStickyFault_BridgeBrownout),
  REMOTE_SENSOR_RESET(
      7, CoreTalonFX::getFault_RemoteSensorReset, CoreTalonFX::getStickyFault_RemoteSensorReset),
  MISSING_DIFFERENTIAL_FX(
      8,
      CoreTalonFX::getFault_MissingDifferentialFX,
      CoreTalonFX::getStickyFault_MissingDifferentialFX),
  REMOTE_SENSOR_POS_OVERFLOW(
      9,
      CoreTalonFX::getFault_RemoteSensorPosOverflow,
      CoreTalonFX::getStickyFault_RemoteSensorPosOverflow),
  OVER_SUPPLY_V(10, CoreTalonFX::getFault_OverSupplyV, CoreTalonFX::getStickyFault_OverSupplyV),
  UNSTABLE_SUPPLY_V(
      11, CoreTalonFX::getFault_UnstableSupplyV, CoreTalonFX::getStickyFault_UnstableSupplyV),
  REVERSE_HARD_LIMIT(
      12, CoreTalonFX::getFault_ReverseHardLimit, CoreTalonFX::getStickyFault_ReverseHardLimit),
  FORWARD_HARD_LIMIT(
      13, CoreTalonFX::getFault_ForwardHardLimit, CoreTalonFX::getStickyFault_ForwardHardLimit),
  REVERSE_SOFT_LIMIT(
      14, CoreTalonFX::getFault_ReverseSoftLimit, CoreTalonFX::getStickyFault_ReverseSoftLimit),
  FORWARD_SOFT_LIMIT(
      15, CoreTalonFX::getFault_ForwardSoftLimit, CoreTalonFX::getStickyFault_ForwardSoftLimit),
  MISSING_SOFT_LIMIT_REMOTE(
      16,
      CoreTalonFX::getFault_MissingSoftLimitRemote,
      CoreTalonFX::getStickyFault_MissingSoftLimitRemote),
  MISSING_HARD_LIMIT_REMOTE(
      17,
      CoreTalonFX::getFault_MissingHardLimitRemote,
      CoreTalonFX::getStickyFault_MissingHardLimitRemote),
  REMOTE_SENSOR_DATA_INVALID(
      18,
      CoreTalonFX::getFault_RemoteSensorDataInvalid,
      CoreTalonFX::getStickyFault_RemoteSensorDataInvalid),
  FUSED_SENSOR_OUT_OF_SYNC(
      19,
      CoreTalonFX::getFault_FusedSensorOutOfSync,
      CoreTalonFX::getStickyFault_FusedSensorOutOfSync),
  STATOR_CURR_LIMIT(
      20, CoreTalonFX::getFault_StatorCurrLimit, CoreTalonFX::getStickyFault_StatorCurrLimit),
  SUPPLY_CURR_LIMIT(
      21, CoreTalonFX::getFault_SupplyCurrLimit, CoreTalonFX::getStickyFault_SupplyCurrLimit),
  USING_FUSED_CANCODER_WHILE_UNLICENSED(
      22,
      CoreTalonFX::getFault_UsingFusedCANcoderWhileUnlicensed,
      CoreTalonFX::getStickyFault_UsingFusedCANcoderWhileUnlicensed),
  STATIC_BRAKE_DISABLED(
      23,
      CoreTalonFX::getFault_StaticBrakeDisabled,
      CoreTalonFX::getStickyFault_StaticBrakeDisabled),
  ROTOR_FAULT_1(24, CoreTalonFX::getFault_RotorFault1, CoreTalonFX::getStickyFault_RotorFault1),
  ROTOR_FAULT_2(25, CoreTalonFX::getFault_RotorFault2, CoreTalonFX::getStickyFault_RotorFault2);

  private final int bit;

  private final Function<CoreTalonFX, StatusSignal<Boolean>> live;
  private final Function<CoreTalonFX, StatusSignal<Boolean>> sticky;

  TalonFXFault(
      int bit,
      Function<CoreTalonFX, StatusSignal<Boolean>> live,
      Function<CoreTalonFX, StatusSignal<Boolean>> sticky) {
    this.bit = bit;
    this.live = live;
    this.sticky = sticky;
  }

  @Override
  public Function<CoreTalonFX, StatusSignal<Boolean>> live() {
    return live;
  }

  @Override
  public Function<CoreTalonFX, StatusSignal<Boolean>> sticky() {
    return sticky;
  }

  @Override
  public int bit() {
    return bit;
  }
}
