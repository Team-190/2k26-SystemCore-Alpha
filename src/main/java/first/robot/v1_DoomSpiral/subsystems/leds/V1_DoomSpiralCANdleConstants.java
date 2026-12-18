package first.robot.v1_DoomSpiral.subsystems.leds;

import edu.wpi.team190.gompeilib.io.led.config.LEDConfig;
import edu.wpi.team190.gompeilib.io.led.config.LEDStripType;
import first.robot.v1_DoomSpiral.V1_DoomSpiralConstants;

public class V1_DoomSpiralCANdleConstants {
  public static final int LED_COUNT = 96;

  public static final LEDConfig LED_CONFIG =
      LEDConfig.builder()
          .withCanId(51)
          .withBus(V1_DoomSpiralConstants.MECHANISM_BUS)
          .withStripType(LEDStripType.GRB)
          .withBrightness(0.75)
          .withKeepRunningOnLossOfSignal(false)
          .build();

  public static final double LOW_BATTERY_VOLTAGE = 11.5;
  public static final int MIN_LOOP_CYCLE_COUNT = 20;
}
