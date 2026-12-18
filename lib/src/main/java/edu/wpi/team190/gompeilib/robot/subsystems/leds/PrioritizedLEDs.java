package edu.wpi.team190.gompeilib.robot.subsystems.leds;

import edu.wpi.team190.gompeilib.io.led.inputs.LEDTelemetryAutoLogged;
import edu.wpi.team190.gompeilib.io.led.interfaces.LEDIO;
import edu.wpi.team190.gompeilib.logging.Trace;
import edu.wpi.team190.gompeilib.robot.subsystems.VirtualSubsystem;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;

/**
 * LEDs that show one pattern at a time, the first of an ordered list whose condition holds. A
 * pattern is sent to the LEDs only when the choice changes, so animations run undisturbed.
 *
 * <p>Every loop it logs the controller's telemetry under its name and the shown pattern's name
 * under {@code <name>/Animation Type}. On an e-stop it shows the e-stop pattern once and stops
 * choosing. For the first loops after boot it leaves the startup pattern up, so the controller has
 * time to come up before patterns change.
 *
 * <p>Build one with {@link #config()}:
 *
 * <pre>{@code
 * new PrioritizedLEDs(io, PrioritizedLEDs.config()
 *     .withStartup("DEFAULT", leds -> leds.setControl(bootFade))
 *     .withStartupLoops(20)
 *     .beforeEachChange(leds -> clearSlots(leds))
 *     .when("SHOOTING", shooter::isShooting, leds -> leds.setControl(green))
 *     .otherwise("DEFAULT", leds -> leds.setControl(redFade))
 *     .build());
 * }</pre>
 */
public class PrioritizedLEDs extends VirtualSubsystem {
  /**
   * One choice: a pattern and when to show it.
   *
   * @param name the pattern's name, logged while it shows
   * @param condition whether to show it, unless an earlier pattern's condition holds
   * @param show sends the pattern to the LEDs
   */
  public record Pattern(String name, BooleanSupplier condition, Consumer<LEDIO> show) {
    public Pattern {
      Objects.requireNonNull(name, "name");
      Objects.requireNonNull(condition, "condition");
      Objects.requireNonNull(show, "show");
    }
  }

  /**
   * What the LEDs show and when.
   *
   * @param name the log prefix
   * @param startupName the name the startup pattern is logged as; while it is the chosen pattern's
   *     name, that pattern isn't sent again
   * @param startup sends the startup pattern, once, when the LEDs are made
   * @param startupLoops how many loops to leave the startup pattern up before choosing
   * @param eStopped sends the e-stop pattern
   * @param beforeEachChange runs before a newly chosen pattern is sent, such as to clear slots
   * @param afterEachChange runs after a newly chosen pattern is sent, such as to restart a status
   *     animation
   * @param patterns the patterns in priority order; the last one's condition should always hold
   */
  public record Config(
      String name,
      String startupName,
      Consumer<LEDIO> startup,
      int startupLoops,
      Consumer<LEDIO> eStopped,
      Consumer<LEDIO> beforeEachChange,
      Consumer<LEDIO> afterEachChange,
      List<Pattern> patterns) {
    public Config {
      Objects.requireNonNull(name, "name");
      Objects.requireNonNull(startupName, "startupName");
      Objects.requireNonNull(startup, "startup");
      Objects.requireNonNull(eStopped, "eStopped");
      Objects.requireNonNull(beforeEachChange, "beforeEachChange");
      Objects.requireNonNull(afterEachChange, "afterEachChange");
      patterns = List.copyOf(patterns);
      if (patterns.isEmpty()) throw new IllegalArgumentException("No patterns to choose from");
      if (startupLoops < 0) throw new IllegalArgumentException("Negative startup loops");
    }
  }

  /** Builds a {@link Config}. */
  public static final class ConfigBuilder {
    private String name = "Leds";
    private String startupName = "STARTUP";
    private Consumer<LEDIO> startup = leds -> {};
    private int startupLoops = 0;
    private Consumer<LEDIO> eStopped = leds -> {};
    private Consumer<LEDIO> beforeEachChange = leds -> {};
    private Consumer<LEDIO> afterEachChange = leds -> {};
    private final List<Pattern> patterns = new ArrayList<>();

    private ConfigBuilder() {}

    /**
     * Sets the log prefix. It defaults to "Leds".
     *
     * @param name the log prefix
     * @return this builder
     */
    public ConfigBuilder withName(String name) {
      this.name = name;
      return this;
    }

    /**
     * Sets the pattern sent when the LEDs are made. It defaults to nothing, logged as "STARTUP".
     *
     * @param name the name it's logged as; a chosen pattern of the same name isn't sent again
     * @param startup sends the pattern
     * @return this builder
     */
    public ConfigBuilder withStartup(String name, Consumer<LEDIO> startup) {
      this.startupName = name;
      this.startup = startup;
      return this;
    }

    /**
     * Sets how many loops to leave the startup pattern up before choosing. It defaults to 0.
     *
     * @param loops the loops
     * @return this builder
     */
    public ConfigBuilder withStartupLoops(int loops) {
      this.startupLoops = loops;
      return this;
    }

    /**
     * Sets the pattern sent once on an e-stop. It defaults to nothing.
     *
     * @param eStopped sends the pattern
     * @return this builder
     */
    public ConfigBuilder onEStop(Consumer<LEDIO> eStopped) {
      this.eStopped = eStopped;
      return this;
    }

    /**
     * Sets what runs before a newly chosen pattern is sent, such as clearing animation slots.
     *
     * @param action the action
     * @return this builder
     */
    public ConfigBuilder beforeEachChange(Consumer<LEDIO> action) {
      this.beforeEachChange = action;
      return this;
    }

    /**
     * Sets what runs after a newly chosen pattern is sent, such as restarting a status animation.
     *
     * @param action the action
     * @return this builder
     */
    public ConfigBuilder afterEachChange(Consumer<LEDIO> action) {
      this.afterEachChange = action;
      return this;
    }

    /**
     * Adds a pattern, after the ones already added.
     *
     * @param name the pattern's name, logged while it shows
     * @param condition when to show it, unless an earlier pattern's condition holds
     * @param show sends the pattern
     * @return this builder
     */
    public ConfigBuilder when(String name, BooleanSupplier condition, Consumer<LEDIO> show) {
      patterns.add(new Pattern(name, condition, show));
      return this;
    }

    /**
     * Adds a pattern that shows when no earlier one does.
     *
     * @param name the pattern's name, logged while it shows
     * @param show sends the pattern
     * @return this builder
     */
    public ConfigBuilder otherwise(String name, Consumer<LEDIO> show) {
      return when(name, () -> true, show);
    }

    /**
     * Builds the config.
     *
     * @return the config
     * @throws IllegalArgumentException if there are no patterns or the startup loops are negative
     */
    public Config build() {
      return new Config(
          name,
          startupName,
          startup,
          startupLoops,
          eStopped,
          beforeEachChange,
          afterEachChange,
          patterns);
    }
  }

  private final LEDIO io;
  private final LEDTelemetryAutoLogged inputs = new LEDTelemetryAutoLogged();
  private final Config config;

  /** The name of the pattern on the LEDs now. */
  @Getter private String shown;

  private int loops = 0;
  private boolean eStopped = false;

  /**
   * Starts a config.
   *
   * @return the builder
   */
  public static ConfigBuilder config() {
    return new ConfigBuilder();
  }

  /**
   * Creates the LEDs and sends the startup pattern.
   *
   * @param io the LED controller
   * @param config what to show and when
   */
  public PrioritizedLEDs(LEDIO io, Config config) {
    this.io = Objects.requireNonNull(io, "io");
    this.config = Objects.requireNonNull(config, "config");
    config.startup().accept(io);
    shown = config.startupName();
  }

  @Override
  @Trace
  public synchronized void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs(config.name(), inputs);

    Logger.recordOutput(config.name() + "/Animation Type", shown);

    if (RobotState.isEStopped()) {
      if (!eStopped) {
        config.eStopped().accept(io);
        eStopped = true;
      }
      return;
    }

    if (loops < config.startupLoops()) {
      loops++;
      return;
    }

    Pattern chosen = choose();
    if (!chosen.name().equals(shown)) {
      config.beforeEachChange().accept(io);
      chosen.show().accept(io);
      shown = chosen.name();
      config.afterEachChange().accept(io);
    }
  }

  /** Returns the first pattern whose condition holds, or the last if none does. */
  private Pattern choose() {
    List<Pattern> patterns = config.patterns();
    for (Pattern pattern : patterns) {
      if (pattern.condition().getAsBoolean()) return pattern;
    }
    return patterns.get(patterns.size() - 1);
  }
}
