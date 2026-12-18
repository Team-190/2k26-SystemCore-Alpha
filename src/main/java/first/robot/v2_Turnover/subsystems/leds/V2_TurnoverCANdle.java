package first.robot.v2_Turnover.subsystems.leds;

import static org.wpilib.units.Units.Hertz;

import edu.wpi.team190.gompeilib.io.led.inputs.LEDTelemetryAutoLogged;
import edu.wpi.team190.gompeilib.io.led.interfaces.LEDIO;
import edu.wpi.team190.gompeilib.io.led.outputs.AnimationDirection;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDAnimation;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDColor;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDRange;
import edu.wpi.team190.gompeilib.io.led.outputs.LEDRequest;
import edu.wpi.team190.gompeilib.logging.Trace;
import edu.wpi.team190.gompeilib.robot.subsystems.VirtualSubsystem;
import first.robot.v2_Turnover.V2_TurnoverRobotState;
import java.util.function.BiConsumer;
import lombok.RequiredArgsConstructor;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Frequency;
import org.wpilib.util.Color;

public class V2_TurnoverCANdle extends VirtualSubsystem {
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
    super();
    this.io = io;
    inputs = new LEDTelemetryAutoLogged();
    lowBatteryTrigger =
        new Trigger(
                () ->
                    RobotController.getBatteryVoltage()
                        < V2_TurnoverCANdleConstants.LOW_BATTERY_VOLTAGE)
            .debounce(.5);
    clearSlots(0, 7);

    io.setControl(
        new LEDAnimation.SingleFade(
            Section.WHOLE.range(),
            1,
            LEDColor.from(Color.WHITE),
            DEFAULT_FRAME_RATE,
            DEFAULT_UPDATE_FREQUENCY));
    lightType = AnimationType.DEFAULT;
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

    if (loopCycleCount <= V2_TurnoverCANdleConstants.MIN_LOOP_CYCLE_COUNT) {
      loopCycleCount++;
      return;
    }

    AnimationType primaryAnimationType = getPrimaryAnimationType();

    if (primaryAnimationType != lightType) {
      clearSlots(1, 7);
      primaryAnimationType.animationSetter.accept(io, Section.MAIN);
      lightType = primaryAnimationType;
      io.setControl(STATUS_RAINBOW);
    }
  }

  private AnimationType getPrimaryAnimationType() {
    if (RobotState.isDisabled()) {
      if (lowBatteryTrigger.getAsBoolean()) {
        return AnimationType.LOW_BATTERY;
      }

      return AnimationType.DEFAULT;
    }

    if (V2_TurnoverRobotState.getLedStates().isIntakeCollecting()) {
      return AnimationType.INTAKE_COLLECTING;
    }

    if (V2_TurnoverRobotState.getLedStates().isShooterShooting()) {
      return AnimationType.SHOOTING;
    }

    if (V2_TurnoverRobotState.getLedStates().isShooterFeeding()) {
      return AnimationType.FEEDING;
    }

    if (V2_TurnoverRobotState.getLedStates().isIntakeSlowRolling()) {
      return AnimationType.INTAKE_SLOWER;
    }

    return AnimationType.DEFAULT;
  }
}
