package edu.wpi.team190.gompeilib.command;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.Command.InterruptionBehavior;
import org.wpilib.command2.Subsystem;
import org.wpilib.telemetry.TelemetryTable;

public class ContinuousConditionalCommandTest extends GompeiLibTestBase {
  /** A command that records what happens to it. */
  private static final class Recording extends Command {
    final String name;
    final List<String> events;
    boolean finished = false;
    boolean disabled = true;
    InterruptionBehavior interruption = InterruptionBehavior.CANCEL_SELF;

    Recording(String name, List<String> events, Subsystem... requirements) {
      this.name = name;
      this.events = events;
      addRequirements(requirements);
    }

    @Override
    public void initialize() {
      events.add(name + " initialize");
    }

    @Override
    public void execute() {
      events.add(name + " execute");
    }

    @Override
    public void end(boolean interrupted) {
      events.add(name + " end " + interrupted);
    }

    @Override
    public boolean isFinished() {
      return finished;
    }

    @Override
    public boolean runsWhenDisabled() {
      return disabled;
    }

    @Override
    public InterruptionBehavior getInterruptionBehavior() {
      return interruption;
    }
  }

  @Test
  public void testRunsTheCommandForTheConditionAndSwapsWhenItChanges() {
    List<String> events = new ArrayList<>();
    AtomicBoolean condition = new AtomicBoolean(true);
    Recording onTrue = new Recording("true", events);
    Recording onFalse = new Recording("false", events);
    ContinuousConditionalCommand command =
        new ContinuousConditionalCommand(onTrue, onFalse, condition::get);

    command.initialize();
    command.execute();
    condition.set(false);
    command.execute();
    command.end(false);

    assertEquals(
        List.of(
            "true initialize",
            "true execute",
            "true end true",
            "false initialize",
            "false execute",
            "false end false"),
        events);
  }

  @Test
  public void testFinishesWhenTheSelectedCommandDoes() {
    List<String> events = new ArrayList<>();
    Recording onTrue = new Recording("true", events);
    Recording onFalse = new Recording("false", events);
    ContinuousConditionalCommand command =
        new ContinuousConditionalCommand(onTrue, onFalse, () -> false);

    command.initialize();
    assertFalse(command.isFinished());
    onTrue.finished = true;
    assertFalse(command.isFinished());
    onFalse.finished = true;
    assertTrue(command.isFinished());
  }

  @Test
  public void testRequiresBothCommandsRequirements() {
    Subsystem first = new Subsystem() {};
    Subsystem second = new Subsystem() {};
    List<String> events = new ArrayList<>();
    ContinuousConditionalCommand command =
        new ContinuousConditionalCommand(
            new Recording("true", events, first),
            new Recording("false", events, second),
            () -> true);

    assertEquals(Set.of(first, second), command.getRequirements());
  }

  @Test
  public void testRunsWhenDisabledOnlyIfBothDo() {
    List<String> events = new ArrayList<>();
    Recording onTrue = new Recording("true", events);
    Recording onFalse = new Recording("false", events);
    assertTrue(new ContinuousConditionalCommand(onTrue, onFalse, () -> true).runsWhenDisabled());

    Recording disabledOnly = new Recording("true", events);
    Recording enabledOnly = new Recording("false", events);
    enabledOnly.disabled = false;
    assertFalse(
        new ContinuousConditionalCommand(disabledOnly, enabledOnly, () -> true).runsWhenDisabled());
  }

  @Test
  public void testCancelsIncomingOnlyIfBothDo() {
    List<String> events = new ArrayList<>();
    Recording firstIncoming = new Recording("true", events);
    Recording secondIncoming = new Recording("false", events);
    firstIncoming.interruption = InterruptionBehavior.CANCEL_INCOMING;
    secondIncoming.interruption = InterruptionBehavior.CANCEL_INCOMING;
    assertEquals(
        InterruptionBehavior.CANCEL_INCOMING,
        new ContinuousConditionalCommand(firstIncoming, secondIncoming, () -> true)
            .getInterruptionBehavior());

    Recording incoming = new Recording("true", events);
    Recording self = new Recording("false", events);
    incoming.interruption = InterruptionBehavior.CANCEL_INCOMING;
    assertEquals(
        InterruptionBehavior.CANCEL_SELF,
        new ContinuousConditionalCommand(incoming, self, () -> true).getInterruptionBehavior());
  }

  @Test
  public void testRejectsNullArguments() {
    List<String> events = new ArrayList<>();
    Recording command = new Recording("true", events);
    assertThrows(
        NullPointerException.class,
        () -> new ContinuousConditionalCommand(null, command, () -> true));
  }

  @Test
  public void testDoesntRunWhenDisabledIfTheTrueCommandDoesnt() {
    List<String> events = new ArrayList<>();
    Recording enabledOnly = new Recording("true", events);
    enabledOnly.disabled = false;
    Recording disabledOnly = new Recording("false", events);
    assertFalse(
        new ContinuousConditionalCommand(enabledOnly, disabledOnly, () -> true).runsWhenDisabled());
  }

  @Test
  public void testCancelsSelfIfTheTrueCommandDoes() {
    List<String> events = new ArrayList<>();
    Recording self = new Recording("true", events);
    Recording incoming = new Recording("false", events);
    incoming.interruption = InterruptionBehavior.CANCEL_INCOMING;
    assertEquals(
        InterruptionBehavior.CANCEL_SELF,
        new ContinuousConditionalCommand(self, incoming, () -> true).getInterruptionBehavior());
  }

  @Test
  public void testLogsBothCommandsAndTheSelectedOne() {
    List<String> events = new ArrayList<>();
    Recording onTrue = new Recording("true", events);
    Recording onFalse = new Recording("false", events);
    onTrue.setName("OnTrue");
    onFalse.setName("OnFalse");
    ContinuousConditionalCommand command =
        new ContinuousConditionalCommand(onTrue, onFalse, () -> false);

    TelemetryTable table = mock(TelemetryTable.class, RETURNS_DEEP_STUBS);
    command.logTo(table);
    verify(table).log("onTrue", "OnTrue");
    verify(table).log("onFalse", "OnFalse");
    verify(table).log("selected", "null");

    command.initialize();
    command.logTo(table);
    verify(table).log("selected", "OnFalse");
  }
}
