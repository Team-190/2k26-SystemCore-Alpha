package edu.wpi.team190.gompeilib.auto;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

import choreo.auto.AutoRoutine;
import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.mockito.MockedConstruction;
import org.mockito.MockedStatic;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;

public class BetterAutoChooserTest extends GompeiLibTestBase {
  private final List<Pose2d> resets = new ArrayList<>();

  @BeforeEach
  public void setUp() {
    DriverStationSim.resetData();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  public void tearDown() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().getDefaultButtonLoop().clear();
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
  }

  private BetterAutoChooser chooser() {
    return new BetterAutoChooser(resets::add);
  }

  @Test
  public void testDefaultsToDoingNothing() {
    BetterAutoChooser chooser = chooser();
    assertEquals("Nothing", chooser.getDefaultName());
    assertEquals("Nothing", chooser.selectedCommand().getName());
    assertEquals("Do Nothing", new BetterAutoChooser("Do Nothing").getDefaultName());
  }

  @Test
  public void testGeneratesTheSelectedAutoOnceWhileDisabled() {
    AtomicInteger generated = new AtomicInteger();
    BetterAutoChooser chooser =
        chooser()
            .addCmd(
                "Score",
                () -> {
                  generated.incrementAndGet();
                  return Commands.none();
                });

    assertEquals("Score", chooser.select("Score"));
    assertEquals("Score", chooser.select("Score"));
    assertEquals(1, generated.get());
    assertEquals("Score", chooser.selectedCommand().getName());
  }

  @Test
  public void testWaitsForTheDriverStationBeforeGenerating() {
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    AtomicInteger generated = new AtomicInteger();
    BetterAutoChooser chooser =
        chooser()
            .addCmd(
                "Score",
                () -> {
                  generated.incrementAndGet();
                  return Commands.none();
                });

    assertEquals("Nothing", chooser.select("Score"));
    assertEquals(0, generated.get());
  }

  @Test
  public void testFallsBackToNothingForAnUnknownAuto() {
    BetterAutoChooser chooser = chooser().addCmd("Score", Commands::none);
    assertEquals("Nothing", chooser.select("Missing"));
  }

  @Test
  public void testResetsThePoseToTheStartingPoseWhenAsked() {
    Pose2d start = new Pose2d(2, 3, Rotation2d.fromDegrees(90));
    BetterAutoChooser chooser = chooser().addCmd("Score", Commands::none, () -> start);
    chooser.select("Score");
    assertEquals(List.of(start), resets);

    BetterAutoChooser quiet = new BetterAutoChooser(resets::add, false);
    quiet.addCmd("Other", Commands::none, () -> start);
    quiet.select("Other");
    assertEquals(1, resets.size());

    quiet.setResetPose(true);
    quiet.addCmd("Third", Commands::none, () -> start);
    quiet.select("Third");
    assertEquals(2, resets.size());
  }

  @Test
  public void testRunsTheOnSelectCommandUntilTheAutoIsTaken() {
    List<String> events = new ArrayList<>();
    BetterAutoChooser chooser =
        chooser()
            .addCmdRoutine(
                "Score",
                Commands::none,
                () -> Commands.startEnd(() -> events.add("start"), () -> events.add("end")));

    // Scheduling starts it; the scheduler's loops would reselect what the dashboard shows
    chooser.select("Score");
    assertEquals(List.of("start"), events);

    chooser.selectedCommand();
    assertEquals(List.of("start", "end"), events);
  }

  @Test
  public void testRoutineConfigurationHoldsItsParts() {
    Pose2d start = new Pose2d(1, 1, Rotation2d.ZERO);
    BetterAutoChooser.AutoRoutineConfiguration config =
        new BetterAutoChooser.AutoRoutineConfiguration(null, () -> start, Commands::none);
    assertNull(config.autoRoutine());
    assertEquals(start, config.startingPose().get());
    assertNotNull(config.prerunCmd().get());
  }

  @Test
  public void testFollowsTheDashboardEveryLoop() {
    String[] shown = {"Score"};
    try (MockedConstruction<LoggedNetworkChooser> dashboard =
        mockConstruction(
            LoggedNetworkChooser.class,
            (mock, context) -> when(mock.get()).thenAnswer(i -> shown[0]))) {
      BetterAutoChooser chooser = chooser().addCmd("Score", Commands::none);
      CommandScheduler.getInstance().getDefaultButtonLoop().poll();
      assertEquals("Score", chooser.selectedCommand().getName());

      // Nothing shown on the dashboard means doing nothing
      shown[0] = null;
      CommandScheduler.getInstance().getDefaultButtonLoop().poll();
      assertEquals("Nothing", chooser.selectedCommand().getName());
    }
  }

  @Test
  public void testDefaultNameConstructorsNeverResetThePoseUnlessAsked() {
    BetterAutoChooser chooser = new BetterAutoChooser();
    assertEquals("Nothing", chooser.getDefaultName());

    // Its pose consumer does nothing, but runs once resetting is turned on
    chooser.setResetPose(true);
    chooser.addCmd("Score", Commands::none, () -> new Pose2d(1, 2, Rotation2d.ZERO));
    assertEquals("Score", chooser.select("Score"));
  }

  @Test
  public void testWaitsForAnAllianceBeforeGenerating() {
    DriverStationSim.setAllianceStationId(AllianceStationID.UNKNOWN);
    DriverStationSim.notifyNewData();
    AtomicInteger generated = new AtomicInteger();
    BetterAutoChooser chooser =
        chooser()
            .addCmd(
                "Score",
                () -> {
                  generated.incrementAndGet();
                  return Commands.none();
                });

    assertEquals("Nothing", chooser.select("Score"));
    assertEquals(0, generated.get());

    // In simulation, taking the auto generates it anyway
    assertEquals("Score", chooser.selectedCommand().getName());
    assertEquals(1, generated.get());
  }

  @Test
  public void testOnARealRobotTakingTheAutoDoesntForceIt() {
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    BetterAutoChooser chooser = chooser().addCmd("Score", Commands::none);
    chooser.select("Score");
    try (MockedStatic<RobotBase> robot = mockStatic(RobotBase.class, CALLS_REAL_METHODS)) {
      robot.when(RobotBase::isSimulation).thenReturn(false);
      assertNotEquals("Score", chooser.selectedCommand().getName());
    }
  }

  @Test
  public void testAddsChoreoRoutines() {
    Pose2d start = new Pose2d(2, 3, Rotation2d.ZERO);
    AutoRoutine routine = mock(AutoRoutine.class);
    when(routine.cmd()).thenAnswer(i -> Commands.none());
    List<String> events = new ArrayList<>();
    BetterAutoChooser chooser =
        chooser()
            .addRoutine("Plain", () -> routine)
            .addRoutine("Placed", () -> routine, () -> start)
            .addRoutineConfig(
                "Configured",
                new BetterAutoChooser.AutoRoutineConfiguration(
                    () -> routine,
                    () -> start,
                    () -> Commands.runOnce(() -> events.add("prerun"))));

    assertEquals("Plain", chooser.select("Plain"));
    assertEquals("Plain", chooser.selectedCommand().getName());
    assertTrue(resets.isEmpty());

    assertEquals("Placed", chooser.select("Placed"));
    assertEquals(List.of(start), resets);

    assertEquals("Configured", chooser.select("Configured"));
    assertEquals(List.of(start, start), resets);
    assertEquals(List.of("prerun"), events);
    verify(routine, times(3)).cmd();
  }
}
