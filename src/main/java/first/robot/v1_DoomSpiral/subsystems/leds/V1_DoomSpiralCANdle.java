package first.robot.v1_DoomSpiral.subsystems.leds;

import static org.wpilib.units.Units.Hertz;

import edu.wpi.team190.gompeilib.io.led.inputs.LEDTelemetryAutoLogged;
import edu.wpi.team190.gompeilib.io.led.interfaces.LEDIO;
import edu.wpi.team190.gompeilib.io.led.outputs.AnimationDirection;
import edu.wpi.team190.gompeilib.io.led.outputs.BounceMode;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDAnimation;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDColor;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDRange;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDRequest;
import edu.wpi.team190.gompeilib.logging.Trace;
import edu.wpi.team190.gompeilib.robot.subsystems.VirtualSubsystem;
import first.robot.Robot;
import first.robot.v1_DoomSpiral.V1_DoomSpiralRobotState;
import java.util.function.BiConsumer;
import lombok.RequiredArgsConstructor;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Frequency;
import org.wpilib.util.Color;

public class V1_DoomSpiralCANdle extends VirtualSubsystem {
  /** The update rate Phoenix gives an animation unless told otherwise. */
  private static final Frequency DEFAULT_UPDATE_FREQUENCY = Hertz.of(20);

  /** The frame rate Phoenix gives an animation unless told otherwise. */
  private static final Frequency DEFAULT_FRAME_RATE = Hertz.of(25);

  private final LEDIO io;
  private final LEDTelemetryAutoLogged inputs;

  private final Trigger lowBatteryTrigger;

  private AnimationType lightType;

  private int loopCycleCount = 0;
  private boolean estopped = false;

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
    super();
    this.io = io;
    inputs = new LEDTelemetryAutoLogged();
    lowBatteryTrigger =
        new Trigger(
                () ->
                    RobotController.getBatteryVoltage()
                        < V1_DoomSpiralCANdleConstants.LOW_BATTERY_VOLTAGE)
            .debounce(.5);
    clearSlots(0, 7);

    io.setControl(
        new LEDAnimation.SingleFade(
            Section.WHOLE.range(),
            1,
            LEDColor.from(Color.RED),
            DEFAULT_FRAME_RATE,
            DEFAULT_UPDATE_FREQUENCY));
    lightType = AnimationType.JITTING;
  }

  private void clearSlots(int startSlot, int endSlot) {
    for (int i = startSlot; i <= endSlot; i++) {
      io.setControl(new LEDAnimation.ClearAnimation(i, DEFAULT_UPDATE_FREQUENCY));
    }
  }

  @Override
  @Trace
  public synchronized void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Leds", inputs);

    Logger.recordOutput("Leds/Animation Type", lightType);

    if (RobotState.isEStopped()) {
      if (!estopped) {
        clearSlots(0, 7);
        AnimationType.E_STOPPED.animationSetter.accept(io, Section.WHOLE);
        estopped = true;
      }

      return;
    }

    if (loopCycleCount <= V1_DoomSpiralCANdleConstants.MIN_LOOP_CYCLE_COUNT) {
      loopCycleCount++;
      return;
    }

    AnimationType primaryAnimationType = getPrimaryAnimationType();

    if (primaryAnimationType != lightType) {
      clearSlots(1, 7);
      primaryAnimationType.animationSetter.accept(io, Section.MAIN);
      lightType = primaryAnimationType;
    }
  }

  private AnimationType getPrimaryAnimationType() {
    if (RobotState.isDisabled()) {

      if (lowBatteryTrigger.getAsBoolean()) {
        return AnimationType.LOW_BATTERY;
      }

      if (Robot.isJitting()) {
        return AnimationType.JITTING;
      }

      return AnimationType.DEFAULT;
    }
    if (RobotState.isAutonomous() && V1_DoomSpiralRobotState.getLedStates().isAutoClimbing()) {
      return AnimationType.AUTO_CLIMB;
    }

    if (V1_DoomSpiralRobotState.getLedStates().isShooterShooting()) {
      return AnimationType.SHOOTING;
    }

    if (V1_DoomSpiralRobotState.getLedStates().isShooterPrepping()) {
      return AnimationType.PREPPING;
    }

    if (V1_DoomSpiralRobotState.getLedStates().isIntakeCollecting()) {
      return AnimationType.INTAKE_COLLECTING;
    }

    if (V1_DoomSpiralRobotState.getLedStates().isSpitting()) {
      return AnimationType.SPITTING;
    }

    if (V1_DoomSpiralRobotState.getLedStates().isIntakeIn()) {
      return AnimationType.INTAKE_IN;
    }

    if (Robot.isJitting()) {
      return AnimationType.JITTING;
    }

    return AnimationType.DEFAULT;
  }
}
