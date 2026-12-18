package first.robot.v2_Turnover.subsystems.leds;

import edu.wpi.team190.gompeilib.io.led.config.LEDConfig;
import edu.wpi.team190.gompeilib.io.led.config.LEDStripType;
import first.robot.v2_Turnover.V2_TurnoverConstants;

public class V2_TurnoverCANdleConstants {
  public static final int LED_COUNT = 74 - 17; // Not so happy accidents

  public static final LEDConfig LED_CONFIG =
      LEDConfig.builder()
          .withCanId(60)
          .withBus(V2_TurnoverConstants.MECHANISM_BUS)
          .withStripType(LEDStripType.GRB)
          .withBrightness(1.0)
          .withKeepRunningOnLossOfSignal(false)
          .build();

  public static final double LOW_BATTERY_VOLTAGE = 11.5;
  public static final int MIN_LOOP_CYCLE_COUNT = 20;
}
