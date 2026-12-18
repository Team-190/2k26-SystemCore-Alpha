package edu.wpi.team190.gompeilib.command;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import java.lang.reflect.Constructor;
import java.lang.reflect.InvocationTargetException;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.simulation.SimHooks;

public class AutoCommandBuilderTest extends GompeiLibTestBase {
  @AfterEach
  public void resumeTiming() {
    SimHooks.resumeTiming();
  }

  /** Runs a command until it finishes, at most a number of loops. */
  private static void run(Command command, int maxLoops) {
    command.initialize();
    for (int i = 0; i < maxLoops && !command.isFinished(); i++) {
      command.execute();
    }
    command.end(false);
  }

  @Test
  public void testRunsEveryCommandInOrderWithNoDelaysByDefault() {
    AutoCommandBuilder.resetAllTimeouts();
    List<Integer> ran = new ArrayList<>();
    Command[] commands = new Command[8];
    for (int i = 0; i < commands.length; i++) {
      int index = i;
      commands[i] = Commands.runOnce(() -> ran.add(index));
    }

    SimHooks.pauseTiming();
    run(AutoCommandBuilder.sequence(commands), 100);

    assertEquals(List.of(0, 1, 2, 3, 4, 5, 6, 7), ran);
  }

  @Test
  public void testSequenceOfNothingFinishes() {
    Command sequence = AutoCommandBuilder.sequence();
    sequence.initialize();
    assertTrue(sequence.isFinished());
  }

  @Test
  public void testCannotBeInstantiated() throws NoSuchMethodException {
    Constructor<AutoCommandBuilder> constructor = AutoCommandBuilder.class.getDeclaredConstructor();
    constructor.setAccessible(true);
    InvocationTargetException thrown =
        assertThrows(InvocationTargetException.class, constructor::newInstance);
    assertInstanceOf(IllegalStateException.class, thrown.getCause());
  }
}
