package first.robot.v2_Turnover.subsystems.leds;

import static org.wpilib.units.Units.Hertz;

import edu.wpi.team190.gompeilib.io.led.interfaces.LEDIO;
import edu.wpi.team190.gompeilib.io.led.outputs.AnimationDirection;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDAnimation;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDColor;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDRange;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDRequest;
import edu.wpi.team190.gompeilib.robot.subsystems.leds.PrioritizedLEDs;
import first.robot.v2_Turnover.V2_TurnoverRobotState;
import java.util.function.BiConsumer;
import java.util.function.Consumer;
import lombok.RequiredArgsConstructor;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Frequency;
import org.wpilib.util.Color;

public class V2_TurnoverCANdle extends PrioritizedLEDs {
  /** The update rate Phoenix gives an animation unless told otherwise. */
  private static final Frequency DEFAULT_UPDATE_FREQUENCY = Hertz.of(20);

  /** The frame rate Phoenix gives an animation unless told otherwise. */
  private static final Frequency DEFAULT_FRAME_RATE = Hertz.of(25);

  private static LEDRequest solid(Section section, Color color) {
    return new LEDRequest.Solid(section.range(), LEDColor.from(color));
  }

  @RequiredArgsConstructor
  private enum AnimationType {
    E_STOPPED((leds, section) -> leds.setControl(solid(section, Color.WHITE))),
    LOW_BATTERY(
        (leds, section) ->
            leds.setControl(
                new LEDAnimation.Strobe(
                    section.range(),
                    section.getSlot(),
                    LEDColor.from(Color.ORANGE),
                    Hertz.of(120),
                    DEFAULT_UPDATE_FREQUENCY))),
    INTAKE_COLLECTING((leds, section) -> leds.setControl(solid(section, Color.AQUA))),
    SHOOTING((leds, section) -> leds.setControl(solid(section, Color.GREEN))),
    FEEDING((leds, section) -> leds.setControl(solid(section, Color.YELLOW))),
    INTAKE_SLOWER((leds, section) -> leds.setControl(solid(section, Color.PURPLE))),
    DEFAULT(
        (leds, section) ->
            leds.setControl(
                new LEDAnimation.SingleFade(
                    section.range(),
                    section.getSlot(),
                    LEDColor.from(Color.RED),
                    Hertz.of(2),
                    DEFAULT_UPDATE_FREQUENCY)));

    public final BiConsumer<LEDIO, Section> animationSetter;
  }

  private enum Section {
    MAIN,
    STATUS,
    WHOLE;

    public int getStart() {
      return switch (this) {
        case STATUS, WHOLE -> 0;
        case MAIN -> 8;
      };
    }

    public int getEnd() {
      return switch (this) {
        case STATUS -> 7;
        case MAIN, WHOLE -> V2_TurnoverCANdleConstants.LED_COUNT;
      };
    }

    public int getSlot() {
      return switch (this) {
        case MAIN -> 1; //  and up to 7 if required
        case STATUS, WHOLE -> 0;
      };
    }

    public LEDRange range() {
      return new LEDRange(getStart(), getEnd());
    }
  }

  /** The rainbow on the status LEDs. */
  private static final LEDAnimation STATUS_RAINBOW =
      new LEDAnimation.Rainbow(
          Section.STATUS.range(),
          Section.STATUS.getSlot(),
          1.0,
          AnimationDirection.FORWARD,
          Hertz.of(80),
          DEFAULT_UPDATE_FREQUENCY);

  public V2_TurnoverCANdle(LEDIO io) {
    super(io, ledConfig());
  }

  /** Clears animation slots, inclusive. */
  private static void clearSlots(LEDIO leds, int startSlot, int endSlot) {
    for (int i = startSlot; i <= endSlot; i++) {
      leds.setControl(new LEDAnimation.ClearAnimation(i, DEFAULT_UPDATE_FREQUENCY));
    }
  }

  /** Shows an animation on the main section. */
  private static Consumer<LEDIO> main(AnimationType type) {
    return leds -> type.animationSetter.accept(leds, Section.MAIN);
  }

  private static PrioritizedLEDs.Config ledConfig() {
    Trigger lowBattery =
        new Trigger(
                () ->
                    RobotController.getBatteryVoltage()
                        < V2_TurnoverCANdleConstants.LOW_BATTERY_VOLTAGE)
            .debounce(.5);
    return PrioritizedLEDs.config()
        .withName("Leds")
        .withStartup(
            AnimationType.DEFAULT.name(),
            leds -> {
              clearSlots(leds, 0, 7);
              leds.setControl(
                  new LEDAnimation.SingleFade(
                      Section.WHOLE.range(),
                      1,
                      LEDColor.from(Color.WHITE),
                      DEFAULT_FRAME_RATE,
                      DEFAULT_UPDATE_FREQUENCY));
            })
        // The old CANdle waited one loop past its minimum
        .withStartupLoops(V2_TurnoverCANdleConstants.MIN_LOOP_CYCLE_COUNT + 1)
        .onEStop(
            leds -> {
              clearSlots(leds, 0, 7);
              AnimationType.E_STOPPED.animationSetter.accept(leds, Section.WHOLE);
            })
        .beforeEachChange(leds -> clearSlots(leds, 1, 7))
        .afterEachChange(leds -> leds.setControl(STATUS_RAINBOW))
        .when(
            AnimationType.LOW_BATTERY.name(),
            () -> RobotState.isDisabled() && lowBattery.getAsBoolean(),
            main(AnimationType.LOW_BATTERY))
        .when(AnimationType.DEFAULT.name(), RobotState::isDisabled, main(AnimationType.DEFAULT))
        .when(
            AnimationType.INTAKE_COLLECTING.name(),
            () -> V2_TurnoverRobotState.getLedStates().isIntakeCollecting(),
            main(AnimationType.INTAKE_COLLECTING))
        .when(
            AnimationType.SHOOTING.name(),
            () -> V2_TurnoverRobotState.getLedStates().isShooterShooting(),
            main(AnimationType.SHOOTING))
        .when(
            AnimationType.FEEDING.name(),
            () -> V2_TurnoverRobotState.getLedStates().isShooterFeeding(),
            main(AnimationType.FEEDING))
        .when(
            AnimationType.INTAKE_SLOWER.name(),
            () -> V2_TurnoverRobotState.getLedStates().isIntakeSlowRolling(),
            main(AnimationType.INTAKE_SLOWER))
        .otherwise(AnimationType.DEFAULT.name(), main(AnimationType.DEFAULT))
        .build();
  }
}
