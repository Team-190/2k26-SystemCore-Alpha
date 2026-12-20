package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import com.limelightvision.Limelight;
import com.limelightvision.sim.LimelightHardware;
import java.util.Optional;

/**
 * The hardware a Limelight instance runs on, which decides the requests it can run. Per Limelight's
 * docs: only the Limelight 4 has an internal IMU and a rewind buffer, and only the 2+ and 3 have
 * illumination LEDs.
 */
public enum LimelightModel {
  /** Limelight 2+. */
  LIMELIGHT_2_PLUS(true, false, false, LimelightHardware.LIMELIGHT_2_PLUS),
  /** Limelight 3. */
  LIMELIGHT_3(true, false, false, LimelightHardware.LIMELIGHT_3),
  /** Limelight 3A. */
  LIMELIGHT_3A(false, false, false, LimelightHardware.LIMELIGHT_3A),
  /** Limelight 3G. */
  LIMELIGHT_3G(false, false, false, LimelightHardware.LIMELIGHT_3G),
  /** Limelight 4. */
  LIMELIGHT_4(false, true, true, LimelightHardware.LIMELIGHT_4),
  /**
   * A USB camera on a SystemCore port, run by SystemCore's Limelight instance, named {@link
   * Limelight#SYSTEMCORE_USB0} through {@link Limelight#SYSTEMCORE_USB3}. Limelight documents
   * rewind for the Limelight 4 only, so these get none.
   */
  SYSTEMCORE_USB(false, false, false, null);

  private final boolean leds;
  private final boolean internalIMU;
  private final boolean rewind;
  private final LimelightHardware simHardware;

  LimelightModel(boolean leds, boolean internalIMU, boolean rewind, LimelightHardware simHardware) {
    this.leds = leds;
    this.internalIMU = internalIMU;
    this.rewind = rewind;
    this.simHardware = simHardware;
  }

  /**
   * Reports whether the model has illumination LEDs.
   *
   * @return whether it has LEDs
   */
  public boolean hasLEDs() {
    return leds;
  }

  /**
   * Reports whether the model has an IMU of its own.
   *
   * @return whether it has an internal IMU
   */
  public boolean hasInternalIMU() {
    return internalIMU;
  }

  /**
   * Reports whether the model keeps a rewind buffer.
   *
   * @return whether it has rewind
   */
  public boolean hasRewind() {
    return rewind;
  }

  /**
   * Gets the simulator preset for the model. A SystemCore USB camera has none: which camera is
   * plugged in decides it.
   *
   * @return the preset, if the model decides one
   */
  public Optional<LimelightHardware> defaultSimHardware() {
    return Optional.ofNullable(simHardware);
  }
}
