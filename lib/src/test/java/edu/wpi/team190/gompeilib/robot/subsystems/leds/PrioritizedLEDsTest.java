package edu.wpi.team190.gompeilib.robot.subsystems.leds;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.io.led.interfaces.LEDIO;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.Logger;
import org.mockito.MockedStatic;
import org.wpilib.simulation.DriverStationSim;

public class PrioritizedLEDsTest extends GompeiLibTestBase {
  private MockedStatic<Logger> logger;
  private LEDIO io;
  private final List<String> events = new ArrayList<>();
  private final AtomicBoolean shooting = new AtomicBoolean(false);
  private final AtomicBoolean intaking = new AtomicBoolean(false);

  @BeforeEach
  public void setUp() {
    logger = mockStatic(Logger.class);
    io = mock(LEDIO.class);
    DriverStationSim.resetData();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  public void tearDown() {
    logger.close();
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
  }

  private PrioritizedLEDs.ConfigBuilder builder() {
    return PrioritizedLEDs.config()
        .withName("Lights")
        .withStartup("DEFAULT", leds -> events.add("startup"))
        .withStartupLoops(2)
        .onEStop(leds -> events.add("estop"))
        .beforeEachChange(leds -> events.add("before"))
        .afterEachChange(leds -> events.add("after"))
        .when("SHOOTING", shooting::get, leds -> events.add("shooting"))
        .when("INTAKING", intaking::get, leds -> events.add("intaking"))
        .otherwise("DEFAULT", leds -> events.add("default"));
  }

  private PrioritizedLEDs leds() {
    return new PrioritizedLEDs(io, builder().build());
  }

  @Test
  public void testSendsTheStartupPatternAndWaitsBeforeChoosing() {
    shooting.set(true);
    PrioritizedLEDs leds = leds();
    assertEquals(List.of("startup"), events);
    assertEquals("DEFAULT", leds.getShown());

    // The two startup loops leave it up
    for (int i = 0; i < 2; i++) leds.periodic();
    assertEquals(List.of("startup"), events);

    leds.periodic();
    assertEquals(List.of("startup", "before", "shooting", "after"), events);
    assertEquals("SHOOTING", leds.getShown());
  }

  @Test
  public void testShowsTheFirstPatternWhoseConditionHoldsOnlyWhenItChanges() {
    PrioritizedLEDs leds = leds();
    for (int i = 0; i < 2; i++) leds.periodic();
    events.clear();

    // DEFAULT was the startup's name, so it isn't sent again
    leds.periodic();
    assertEquals(List.of(), events);

    intaking.set(true);
    leds.periodic();
    leds.periodic();
    assertEquals(List.of("before", "intaking", "after"), events);

    events.clear();
    shooting.set(true);
    leds.periodic();
    assertEquals(List.of("before", "shooting", "after"), events);

    events.clear();
    shooting.set(false);
    intaking.set(false);
    leds.periodic();
    assertEquals(List.of("before", "default", "after"), events);
  }

  @Test
  public void testFallsBackToTheLastPatternWhenNoConditionHolds() {
    PrioritizedLEDs leds =
        new PrioritizedLEDs(
            io,
            PrioritizedLEDs.config().when("ONLY", () -> false, l -> events.add("only")).build());
    leds.periodic();
    assertEquals(List.of("only"), events);
    assertEquals("ONLY", leds.getShown());

    // The default e-stop hook sends nothing and stops choosing
    DriverStationSim.setEStop(true);
    DriverStationSim.notifyNewData();
    events.clear();
    leds.periodic();
    assertTrue(events.isEmpty());
  }

  @Test
  public void testShowsTheEStopPatternOnceAndStopsChoosing() {
    PrioritizedLEDs leds = leds();
    events.clear();
    DriverStationSim.setEStop(true);
    DriverStationSim.notifyNewData();
    shooting.set(true);

    for (int i = 0; i < 10; i++) leds.periodic();
    assertEquals(List.of("estop"), events);
  }

  @Test
  public void testLogsTheTelemetryAndTheShownPattern() {
    PrioritizedLEDs leds = leds();
    leds.periodic();
    verify(io).updateInputs(any());
    logger.verify(() -> Logger.processInputs(eq("Lights"), any()));
    logger.verify(() -> Logger.recordOutput("Lights/Animation Type", "DEFAULT"));
  }

  @Test
  public void testConfigDefaults() {
    PrioritizedLEDs.Config config = PrioritizedLEDs.config().otherwise("ONLY", l -> {}).build();
    assertEquals("Leds", config.name());
    assertEquals("STARTUP", config.startupName());
    assertEquals(0, config.startupLoops());
    assertEquals(1, config.patterns().size());
    assertEquals("ONLY", config.patterns().get(0).name());
    assertTrue(config.patterns().get(0).condition().getAsBoolean());
  }

  @Test
  public void testConfigRejectsNoPatternsOrNegativeStartupLoops() {
    assertThrows(IllegalArgumentException.class, () -> PrioritizedLEDs.config().build());
    assertThrows(
        IllegalArgumentException.class,
        () -> PrioritizedLEDs.config().withStartupLoops(-1).otherwise("A", l -> {}).build());
    assertThrows(
        NullPointerException.class, () -> new PrioritizedLEDs.Pattern(null, () -> true, l -> {}));
  }

  @Test
  public void testDefaultHooksLetAPatternChangeThrough() {
    PrioritizedLEDs leds =
        new PrioritizedLEDs(
            io, PrioritizedLEDs.config().otherwise("ONLY", l -> events.add("only")).build());
    leds.periodic();
    assertEquals(List.of("only"), events);
    assertEquals("ONLY", leds.getShown());
  }
}
