package first.robot.v1_DoomSpiral.subsystems.leds;

import static org.wpilib.units.Units.Hertz;

import edu.wpi.team190.gompeilib.io.led.interfaces.LEDIO;
import edu.wpi.team190.gompeilib.io.led.outputs.AnimationDirection;
import edu.wpi.team190.gompeilib.io.led.outputs.BounceMode;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDAnimation;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDColor;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDRange;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDRequest;
import edu.wpi.team190.gompeilib.robot.subsystems.leds.PrioritizedLEDs;
import first.robot.Robot;
import first.robot.v1_DoomSpiral.V1_DoomSpiralRobotState;
import java.util.function.BiConsumer;
import java.util.function.Consumer;
import lombok.RequiredArgsConstructor;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Frequency;
import org.wpilib.util.Color;

public class V1_DoomSpiralCANdle extends PrioritizedLEDs {
  /** The update rate Phoenix gives an animation unless told otherwise. */
  private static final Frequency DEFAULT_UPDATE_FREQUENCY = Hertz.of(20);

  /** The frame rate Phoenix gives an animation unless told otherwise. */
  private static final Frequency DEFAULT_FRAME_RATE = Hertz.of(25);

  @RequiredArgsConstructor
  private enum AnimationType {
    E_STOPPED(
        (leds, section) ->
            leds.setControl(new LEDRequest.Solid(section.range(), LEDColor.from(Color.RED)))),
    LOW_BATTERY(
        (leds, section) ->
            leds.setControl(
                new LEDAnimation.Strobe(
                    section.range(),
                    section.getSlot(),
                    LEDColor.from(Color.ORANGE),
                    Hertz.of(120),
                    DEFAULT_UPDATE_FREQUENCY))),
    INTAKE_IN(
        (leds, section) ->
            leds.setControl(
                new LEDRequest.Solid(section.range(), LEDColor.from(Color.DARK_ORANGE)))),
    INTAKE_COLLECTING(
        (leds, section) ->
            flowFromCenter(leds, section, LEDColor.from(Color.AQUA), AnimationDirection.BACKWARD)),
    PREPPING(
        (leds, section) ->
            leds.setControl(
                new LEDAnimation.Strobe(
                    section.range(),
                    section.getSlot(),
                    LEDColor.from(Color.GREEN),
                    Hertz.of(50),
                    DEFAULT_UPDATE_FREQUENCY))),
    SHOOTING(
        (leds, section) -> {
          leds.setControl(
              new LEDAnimation.Strobe(
                  section.range(),
                  section.getSlot() + 1,
                  LEDColor.from(
                      MatchState.getAlliance().orElse(Alliance.BLUE).equals(Alliance.RED)
                          ? Color.RED
                          : Color.BLUE),
                  DEFAULT_FRAME_RATE,
                  Hertz.of(0)));
          leds.setControl(
              new LEDAnimation.Larson(
                  section.range(),
                  section.getSlot(),
                  LEDColor.from(Color.GOLDENROD),
                  5,
                  BounceMode.FRONT,
                  Hertz.of(200),
                  DEFAULT_UPDATE_FREQUENCY));
        }),
    SPITTING(
        (leds, section) ->
            flowFromCenter(leds, section, LEDColor.from(Color.PURPLE), AnimationDirection.FORWARD)),
    AUTO_CLIMB(
        (leds, section) ->
            leds.setControl(
                new LEDAnimation.Rainbow(
                    section.range(),
                    section.getSlot(),
                    1.0,
                    AnimationDirection.FORWARD,
                    Hertz.of(150),
                    DEFAULT_UPDATE_FREQUENCY))),
    JITTING(
        (leds, section) ->
            leds.setControl(
                new LEDAnimation.SingleFade(
                    section.range(),
                    section.getSlot(),
                    new LEDColor(204, 255, 0),
                    Hertz.of(30),
                    DEFAULT_UPDATE_FREQUENCY))),
    DEFAULT(
        (leds, section) ->
            leds.setControl(
                new LEDAnimation.SingleFade(
                    section.range(),
                    section.getSlot(),
                    LEDColor.from(Color.GREEN),
                    Hertz.of(30),
                    DEFAULT_UPDATE_FREQUENCY)));

    public final BiConsumer<LEDIO, Section> animationSetter;
  }

  /**
   * Flows a color across each half of a section at 70 Hz, the halves mirroring each other.
   *
   * @param leds the LEDs
   * @param section the section
   * @param color the color
   * @param upperDirection the upper half's direction; the lower half runs the other way
   */
  private static void flowFromCenter(
      LEDIO leds, Section section, LEDColor color, AnimationDirection upperDirection) {
    int middle = section.getStart() + (section.getEnd() - section.getStart()) / 2;
    AnimationDirection lowerDirection =
        upperDirection == AnimationDirection.FORWARD
            ? AnimationDirection.BACKWARD
            : AnimationDirection.FORWARD;
    leds.setControl(
        new LEDAnimation.ColorFlow(
            new LEDRange(middle + 1, section.getEnd()),
            section.getSlot(),
            color,
            upperDirection,
            Hertz.of(70),
            DEFAULT_UPDATE_FREQUENCY));
    leds.setControl(
        new LEDAnimation.ColorFlow(
            new LEDRange(section.getStart() + 1, middle),
            section.getSlot() + 1,
            color,
            lowerDirection,
            Hertz.of(70),
            DEFAULT_UPDATE_FREQUENCY));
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
        case MAIN, WHOLE -> V1_DoomSpiralCANdleConstants.LED_COUNT;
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

  public V1_DoomSpiralCANdle(LEDIO io) {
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
                        < V1_DoomSpiralCANdleConstants.LOW_BATTERY_VOLTAGE)
            .debounce(.5);
    return PrioritizedLEDs.config()
        .withName("Leds")
        .withStartup(
            AnimationType.JITTING.name(),
            leds -> {
              clearSlots(leds, 0, 7);
              leds.setControl(
                  new LEDAnimation.SingleFade(
                      Section.WHOLE.range(),
                      1,
                      LEDColor.from(Color.RED),
                      DEFAULT_FRAME_RATE,
                      DEFAULT_UPDATE_FREQUENCY));
            })
        // The old CANdle waited one loop past its minimum
        .withStartupLoops(V1_DoomSpiralCANdleConstants.MIN_LOOP_CYCLE_COUNT + 1)
        .onEStop(
            leds -> {
              clearSlots(leds, 0, 7);
              AnimationType.E_STOPPED.animationSetter.accept(leds, Section.WHOLE);
            })
        .beforeEachChange(leds -> clearSlots(leds, 1, 7))
        .when(
            AnimationType.LOW_BATTERY.name(),
            () -> RobotState.isDisabled() && lowBattery.getAsBoolean(),
            main(AnimationType.LOW_BATTERY))
        .when(
            AnimationType.JITTING.name(),
            () -> RobotState.isDisabled() && Robot.isJitting(),
            main(AnimationType.JITTING))
        .when(AnimationType.DEFAULT.name(), RobotState::isDisabled, main(AnimationType.DEFAULT))
        .when(
            AnimationType.AUTO_CLIMB.name(),
            () ->
                RobotState.isAutonomous()
                    && V1_DoomSpiralRobotState.getLedStates().isAutoClimbing(),
            main(AnimationType.AUTO_CLIMB))
        .when(
            AnimationType.SHOOTING.name(),
            () -> V1_DoomSpiralRobotState.getLedStates().isShooterShooting(),
            main(AnimationType.SHOOTING))
        .when(
            AnimationType.PREPPING.name(),
            () -> V1_DoomSpiralRobotState.getLedStates().isShooterPrepping(),
            main(AnimationType.PREPPING))
        .when(
            AnimationType.INTAKE_COLLECTING.name(),
            () -> V1_DoomSpiralRobotState.getLedStates().isIntakeCollecting(),
            main(AnimationType.INTAKE_COLLECTING))
        .when(
            AnimationType.SPITTING.name(),
            () -> V1_DoomSpiralRobotState.getLedStates().isSpitting(),
            main(AnimationType.SPITTING))
        .when(
            AnimationType.INTAKE_IN.name(),
            () -> V1_DoomSpiralRobotState.getLedStates().isIntakeIn(),
            main(AnimationType.INTAKE_IN))
        .when(AnimationType.JITTING.name(), Robot::isJitting, main(AnimationType.JITTING))
        .otherwise(AnimationType.DEFAULT.name(), main(AnimationType.DEFAULT))
        .build();
  }
}
