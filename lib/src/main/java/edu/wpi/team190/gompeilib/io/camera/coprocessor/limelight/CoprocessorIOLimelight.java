package edu.wpi.team190.gompeilib.io.camera.coprocessor.limelight;

import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Watts;

import com.limelightvision.HardwareData;
import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.config.CoprocessorConfig;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.inputs.CoprocessorTelemetry;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces.CoprocessorIO;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces.CoprocessorIOFactory;
import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.MonocularCameraIOLimelight;

/**
 * The coprocessor half of a Limelight. A Limelight is a camera and a coprocessor in one: build both
 * halves under the same name, this one and a {@link MonocularCameraIOLimelight}.
 */
public class CoprocessorIOLimelight implements CoprocessorIO {
  /** Builds the coprocessor half of a Limelight. */
  public static final CoprocessorIOFactory FACTORY = CoprocessorIOLimelight::new;

  private final Limelight limelight;

  /**
   * Creates the coprocessor half of a Limelight.
   *
   * @param config the coprocessor's config; its name is the Limelight's NetworkTables name
   */
  public CoprocessorIOLimelight(CoprocessorConfig config) {
    this(new Limelight(config.name));
  }

  /**
   * Creates the coprocessor half of a Limelight already built.
   *
   * @param limelight the Limelight
   */
  CoprocessorIOLimelight(Limelight limelight) {
    this.limelight = limelight;
  }

  @Override
  public boolean isConnected() {
    return limelight.isConnected();
  }

  @Override
  public void updateInputs(CoprocessorTelemetry telemetry) {
    LimelightResults results = limelight.getLatestResults();
    HardwareData hardware = results.hardware;

    telemetry.connected = limelight.isConnected();
    telemetry.networkTablesConnected = results.ntConnected;
    telemetry.name = limelight.getName();
    telemetry.protocolVersion = limelight.getProtocolVersion();
    telemetry.cpuTemperature = Celsius.of(hardware.cpuTempCelsius);
    telemetry.cpuUtilizationPercent = hardware.cpuUsagePercent;
    telemetry.memoryUtilizationPercent = hardware.ramUsagePercent;
    telemetry.diskFreeMB = hardware.diskFreeMB;
    telemetry.diskTotalMB = hardware.diskTotalMB;
    telemetry.diskUtilizationPercent =
        hardware.diskTotalMB > 0
            ? 100.0 * (hardware.diskTotalMB - hardware.diskFreeMB) / hardware.diskTotalMB
            : 0.0;
    telemetry.acceleratorPresent = hardware.accelPresent;
    telemetry.acceleratorType = hardware.accelType;
    telemetry.acceleratorPower = Watts.of(hardware.accelPowerWatts);
    telemetry.acceleratorTemperature = Celsius.of(hardware.accelTempCelsius);
    telemetry.acceleratorThrottling = hardware.accelThrottling;
    telemetry.error = results.error;
  }
}
