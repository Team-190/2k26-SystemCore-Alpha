package edu.wpi.team190.gompeilib.command;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.simulation.SimHooks;

public class SuppliedWaitCommandTest extends GompeiLibTestBase {
  @AfterEach
  public void resumeTiming() {
    SimHooks.resumeTiming();
  }

  @Test
  public void testFinishesOnceTheSuppliedTimeHasPassed() {
    SimHooks.pauseTiming();
    SuppliedWaitCommand command = new SuppliedWaitCommand(() -> 1.0);
    command.initialize();

    SimHooks.stepTiming(0.9);
    assertFalse(command.isFinished());
    SimHooks.stepTiming(0.2);
    assertTrue(command.isFinished());
    command.end(false);
  }

  @Test
  public void testReadsTheDurationEveryCheck() {
    SimHooks.pauseTiming();
    AtomicReference<Double> seconds = new AtomicReference<>(5.0);
    SuppliedWaitCommand command = new SuppliedWaitCommand(seconds::get);
    command.initialize();

    SimHooks.stepTiming(1.0);
    assertFalse(command.isFinished());
    seconds.set(0.5);
    assertTrue(command.isFinished());
  }

  @Test
  public void testRestartsItsTimerEachTimeItStarts() {
    SimHooks.pauseTiming();
    SuppliedWaitCommand command = new SuppliedWaitCommand(() -> 1.0);
    command.initialize();
    SimHooks.stepTiming(2.0);
    assertTrue(command.isFinished());

    command.initialize();
    assertFalse(command.isFinished());
  }

  @Test
  public void testRunsWhenDisabled() {
    assertTrue(new SuppliedWaitCommand(() -> 0.0).runsWhenDisabled());
  }
}
