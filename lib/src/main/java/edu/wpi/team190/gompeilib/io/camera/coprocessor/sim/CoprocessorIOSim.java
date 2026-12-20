package edu.wpi.team190.gompeilib.io.camera.coprocessor.sim;

import edu.wpi.team190.gompeilib.io.camera.coprocessor.config.CoprocessorConfig;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.inputs.CoprocessorTelemetry;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces.CoprocessorIO;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces.CoprocessorIOFactory;

/**
 * A simulated coprocessor: always connected, under its configured name. Camera simulators model the
 * camera only, so every other reading stays at its default.
 */
public class CoprocessorIOSim implements CoprocessorIO {
  /** Builds simulated coprocessors. */
  public static final CoprocessorIOFactory FACTORY = CoprocessorIOSim::new;

  private final String name;

  /**
   * Creates a simulated coprocessor.
   *
   * @param config the coprocessor's config
   */
  public CoprocessorIOSim(CoprocessorConfig config) {
    this.name = config.name;
  }

  @Override
  public boolean isConnected() {
    return true;
  }

  @Override
  public void updateInputs(CoprocessorTelemetry telemetry) {
    telemetry.connected = true;
    telemetry.networkTablesConnected = true;
    telemetry.name = name;
  }
}
